#!/usr/bin/env python3
"""Checks the app's MJCF and URDF exports against the app's own results, in MuJoCo.

Usage:
    EXPORT_DIR=/some/dir npx vitest run tests/export.test.ts     # writes <id>.xml, <id>.urdf, <id>.json
    python tools/check_export.py /some/dir

For every model and every reference step (about 5 across the range of motion) it checks:

1. pose: the MJCF loads; the tree coordinates are set from the app's body poses (hinge angle, slide
   distance, ball quaternion, free-joint pose); after forward kinematics every site must sit where the
   app puts that point (largest error in mm), and every loop-closing constraint and rod must be
   satisfied (largest residual in mm, and in degrees for welds).
2. statics: at zero speed, with the app's loads applied through xfrc_applied, gravity, and the app's
   actuator and motor forces as controls, the generalized force left over, projected onto the motions
   the constraints allow (the null space of the constraint Jacobian), must be ~0. It is reported
   relative to the size of the applied generalized forces; the same number with all controls at zero
   is printed beside it to show that the check can fail. The weight of the tiny stand-in masses the
   export gives to massless parts is taken back out, since the app has none.
3. urdf: the URDF loads in MuJoCo; its joints are set from the app's poses and every point of every
   link must sit where the app puts it.

It prints one line per model and check with the largest error and exits non-zero on failure.

Loads at run time: the export writes each load as <custom><numeric name="load_..." data="fx fy fz follow">
with a site of the same name. In a simulation, at every step:
    F = numeric[:3] (rotated by the body's rotation from the drawn pose when follow == 1)
    d.xfrc_applied[body] = [F, cross(site_xpos - xipos[body], F)]
which is what apply_loads() below does.
"""
import glob
import json
import os
import sys

import mujoco
import numpy as np

POS_TOL = 1e-6  # x model size
CON_TOL = 1e-6  # x model size
EQ_TOL = 1e-6  # relative statics residual
URDF_TOL = 1e-6  # x model size


# ---------------------------------------------------------------------------
# App poses

class AppPoses:
    def __init__(self, ref, step):
        self.ids = ref["bodyIds"]
        self.origins = [np.array(o, float) for o in ref["origins"]]
        self.poses = step["poses"]
        self.values = step["values"]

    def R(self, body):
        if body == "ground" or body not in self.ids:
            return np.eye(3)
        return np.array(self.poses[self.ids.index(body)]["R"], float).reshape(3, 3)

    def X(self, body, drawn):
        """World position (mm) at this step of a drawn-pose point carried by body."""
        drawn = np.array(drawn, float)
        if body == "ground" or body not in self.ids:
            return drawn
        i = self.ids.index(body)
        return np.array(self.poses[i]["p"], float) + self.R(body) @ (drawn - self.origins[i])


def quat_of(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).reshape(9))
    return q


def angle_about(R, u):
    q = quat_of(R)
    return 2.0 * np.arctan2(np.dot(q[1:], u), q[0])


def rel(app, parent, child, f):
    """Rotation of child relative to parent, and displacement (mm, parent axes) of point f carried by child vs parent."""
    Rp = app.R(parent)
    Rrel = Rp.T @ app.R(child)
    d = Rp.T @ (app.X(child, f) - app.X(parent, f))
    return Rrel, d


# ---------------------------------------------------------------------------
# MJCF

def mj_set_pose(m, d, ref, app):
    """qpos from the app's poses, read from the structure of the loaded MJCF."""
    bodies = ref["map"]["mjBodies"]
    name = lambda b: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    d.qpos[:] = m.qpos0
    for j in range(m.njnt):
        b = m.jnt_bodyid[j]
        info = bodies[name(b)]
        child = info["body"]
        f = np.array(info["frame"], float)
        pb = m.body_parentid[b]
        parent = "ground" if pb == 0 else bodies[name(pb)]["body"]
        a = m.jnt_qposadr[j]
        t = m.jnt_type[j]
        u = m.jnt_axis[j]
        if t == mujoco.mjtJoint.mjJNT_FREE:
            d.qpos[a:a + 3] = app.X(child, f) / 1000.0
            d.qpos[a + 3:a + 7] = quat_of(app.R(child))
            continue
        Rrel, disp = rel(app, parent, child, f)
        if t == mujoco.mjtJoint.mjJNT_HINGE:
            d.qpos[a] = angle_about(Rrel, u)
        elif t == mujoco.mjtJoint.mjJNT_SLIDE:
            d.qpos[a] = np.dot(disp, u) / 1000.0
        elif t == mujoco.mjtJoint.mjJNT_BALL:
            d.qpos[a:a + 4] = quat_of(Rrel)
    # The joint coordinates must also equal the app's own hinge angles and slide travels (sign and zero).
    worst = 0.0
    for jid, info in ref["map"]["joints"].items():
        want = app.values.get(f"coord:{jid}")
        if want is None or len(info["names"]) != 1:
            continue
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, info["names"][0])
        q = d.qpos[m.jnt_qposadr[j]]
        if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
            e = (np.degrees(q) - want + 180.0) % 360.0 - 180.0  # deg
            worst = max(worst, abs(e))
        else:
            worst = max(worst, abs(1000 * q - want))  # mm
    return worst


def site_id(m, n):
    i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)
    if i < 0:
        raise KeyError(f"site {n!r} not in the MJCF")
    return i


def constraint_rows(m, d):
    """Jacobian rows (n x nv) and residuals (mm, deg) of every equality constraint, computed from sites."""
    rows = []
    pos_res = 0.0
    rot_res = 0.0
    for e in range(m.neq):
        t = int(m.eq_type[e])
        if t in (int(mujoco.mjtEq.mjEQ_CONNECT), int(mujoco.mjtEq.mjEQ_WELD)):
            if int(m.eq_objtype[e]) != int(mujoco.mjtObj.mjOBJ_SITE):
                raise ValueError("expected site-based constraints")
            s1, s2 = m.eq_obj1id[e], m.eq_obj2id[e]
            J1p, J1r = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            J2p, J2r = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, J1p, J1r, s1)
            mujoco.mj_jacSite(m, d, J2p, J2r, s2)
            rows.append(J1p - J2p)
            pos_res = max(pos_res, 1000 * np.linalg.norm(d.site_xpos[s1] - d.site_xpos[s2]))
            if t == int(mujoco.mjtEq.mjEQ_WELD):
                rows.append(J1r - J2r)
                R1 = d.site_xmat[s1].reshape(3, 3)
                R2 = d.site_xmat[s2].reshape(3, 3)
                c = np.clip((np.trace(R1.T @ R2) - 1) / 2, -1, 1)
                rot_res = max(rot_res, np.degrees(np.arccos(c)))
        elif t == int(mujoco.mjtEq.mjEQ_TENDON):
            k = m.eq_obj1id[e]
            adr = m.tendon_adr[k]
            if m.tendon_num[k] != 2:
                raise ValueError("expected two-site tendons")
            sa, sb = m.wrap_objid[adr], m.wrap_objid[adr + 1]
            x = d.site_xpos[sb] - d.site_xpos[sa]
            L = np.linalg.norm(x)
            Ja, Jb = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, Ja, None, sa)
            mujoco.mj_jacSite(m, d, Jb, None, sb)
            rows.append(((x / L) @ (Jb - Ja))[None, :])
            pos_res = max(pos_res, 1000 * abs(d.ten_length[k] - m.tendon_length0[k]))
        else:
            raise ValueError(f"unexpected equality type {t}")
    J = np.vstack(rows) if rows else np.zeros((0, m.nv))
    return J, pos_res, rot_res


def null_space(J, nv):
    if J.shape[0] == 0:
        return np.eye(nv)
    _, s, Vt = np.linalg.svd(J)
    tol = max(J.shape) * np.finfo(float).eps * 1e3 * (s[0] if len(s) else 1)
    rank = int(np.sum(s > tol))
    return Vt[rank:].T


def apply_loads(m, d, ref, app, mjname_of_body):
    """Sets xfrc_applied from the app's loads; returns the same generalized force through mj_applyFT, for a cross-check."""
    d.xfrc_applied[:] = 0
    q = np.zeros(m.nv)
    for ld in ref["loads"]:
        info = ref["map"]["loads"].get(ld["id"])
        if not info:
            continue
        s = site_id(m, info["site"])
        b = m.site_bodyid[s]
        F = np.array(ld["force"], float)
        if ld.get("follow"):
            F = app.R(ld["body"]) @ F
        x = d.site_xpos[s].copy()
        d.xfrc_applied[b, :3] += F
        d.xfrc_applied[b, 3:] += np.cross(x - d.xipos[b], F)
        mujoco.mj_applyFT(m, d, F, np.zeros(3), x, b, q)
    return q


def check_mjcf(path, ref, size):
    m = mujoco.MjModel.from_xml_path(path)
    d = mujoco.MjData(m)
    bodies = ref["map"]["mjBodies"]
    sites = ref["map"]["sites"]
    worst_pos = worst_con = worst_rot = worst_coord = 0.0
    eq_rows = []
    rod_len_err = 0.0
    statics_ok = None
    g = np.array(ref["gravity"], float)
    for step in ref["steps"]:
        app = AppPoses(ref, step)
        worst_coord = max(worst_coord, mj_set_pose(m, d, ref, app))
        d.qvel[:] = 0
        mujoco.mj_fwdPosition(m, d)
        # 1. every site where the app puts the point
        for n, s in sites.items():
            i = site_id(m, n)
            want = np.array(step["points"][s["body"]][s["point"]], float) if s.get("point") else app.X(s["body"], s["pos"])
            worst_pos = max(worst_pos, np.linalg.norm(1000 * d.site_xpos[i] - want))
        J, pres, rres = constraint_rows(m, d)
        worst_con = max(worst_con, pres)
        worst_rot = max(worst_rot, rres)
        for lid, info in ref["map"]["links"].items():
            k = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, info["tendon"])
            if info.get("equality"):
                rod_len_err = max(rod_len_err, abs(1000 * d.ten_length[k] - info["length"]))
            else:  # actuator length against the app's reported length
                app_len = step["values"].get(f"length:{lid}")
                if app_len is not None:
                    worst_pos = max(worst_pos, abs(1000 * d.ten_length[k] - app_len))

        # 2. statics
        if ref["hasMotion"] or not step["balanced"]:
            continue
        for a in range(m.nu):
            key = ref["map"]["actuators"][mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)]
            d.ctrl[a] = step["values"][key]
        qload = apply_loads(m, d, ref, app, None)
        mujoco.mj_forward(m, d)
        q_x = d.qfrc_smooth - (d.qfrc_actuator - d.qfrc_bias + d.qfrc_passive)  # what xfrc_applied adds
        xfrc_vs_ft = np.max(np.abs(q_x - qload)) if m.nv else 0.0
        bias = d.qfrc_bias.copy()
        for name, info in bodies.items():  # take the stand-in weights back out
            if info["placeholder"]:
                b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
                Jc = np.zeros((3, m.nv))
                mujoco.mj_jacBodyCom(m, d, Jc, None, b)
                bias += Jc.T @ (m.body_mass[b] * g)
        net = d.qfrc_actuator + q_x - bias
        scale = np.linalg.norm(d.qfrc_actuator) + np.linalg.norm(q_x) + np.linalg.norm(bias)
        N = null_space(J, m.nv)
        r = np.linalg.norm(N.T @ net) / scale if scale > 0 else 0.0
        r0 = np.linalg.norm(N.T @ (q_x - bias)) / scale if scale > 0 else 0.0
        eq_rows.append((r, r0, xfrc_vs_ft, N.shape[1]))
    # The "drawn" key must be the drawn pose: qpos0 (identity rotations, free bodies where drawn).
    key_err = float(np.max(np.abs(m.key_qpos[0] - m.qpos0))) if m.nkey and m.nq else 0.0
    worst_coord = max(worst_coord, key_err)
    warnings = [w.number for w in d.warning]
    out = {
        "pos": worst_pos,
        "con": worst_con,
        "rot": worst_rot,
        "rod": rod_len_err,
        "coord": worst_coord,
        "warnings": sum(warnings),
    }
    if eq_rows:
        out["eq"] = max(r[0] for r in eq_rows)
        out["eq0"] = (min(r[1] for r in eq_rows), max(r[1] for r in eq_rows))
        out["ft"] = max(r[2] for r in eq_rows)
        out["free"] = eq_rows[0][3]
    return out


# ---------------------------------------------------------------------------
# URDF

def ball_xyz(R):
    """Angles a, b, c with R = Rx(a) Ry(b) Rz(c)."""
    b = np.arcsin(np.clip(R[0, 2], -1, 1))
    a = np.arctan2(-R[1, 2], R[2, 2])
    c = np.arctan2(-R[0, 1], R[0, 0])
    return a, b, c


def check_urdf(path, ref, size):
    text = open(path).read()
    parsed = None
    try:  # a second, ROS-style parser when it is installed (pip install urdf-parser-py)
        from urdf_parser_py.urdf import URDF

        r = URDF.from_xml_string(text)
        if r.get_root() != "world":
            raise ValueError(f"root link is {r.get_root()!r}, not 'world'")
        parsed = f"urdf_parser_py: {len(r.links)} links, {len(r.joints)} joints"
    except ImportError:
        parsed = "urdf_parser_py not installed"
    # MuJoCo-only settings so every link stays a body of its own (nothing written into the file).
    text = text.replace("<robot ", '<robot ', 1)
    i = text.index(">", text.index("<robot ")) + 1
    text = text[:i] + '\n<mujoco><compiler fusestatic="false" discardvisual="true"/></mujoco>' + text[i:]
    m = mujoco.MjModel.from_xml_string(text)
    d = mujoco.MjData(m)
    links = ref["map"]["urdfLinks"]
    sites = ref["map"]["sites"]
    worst = 0.0
    coord = 0.0
    for step in ref["steps"]:
        app = AppPoses(ref, step)
        d.qpos[:] = m.qpos0
        balls = {}
        for jn in ref["map"]["urdf"]:
            if jn["kind"] == "fixed":
                continue
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn["name"])
            if j < 0:
                raise KeyError(f"URDF joint {jn['name']!r} not loaded")
            a = m.jnt_qposadr[j]
            f = np.array(jn["frame"], float)
            Rrel, disp = rel(app, jn["parent"], jn["child"], f)
            u = np.array(jn["axis"], float)
            k = jn["kind"]
            if k == "free":
                d.qpos[a:a + 3] = app.X(jn["child"], f) / 1000.0
                d.qpos[a + 3:a + 7] = quat_of(app.R(jn["child"]))
            elif k == "hinge":
                d.qpos[a] = angle_about(Rrel, u)
            elif k == "slide":
                d.qpos[a] = np.dot(disp, u) / 1000.0
            want = step["values"].get(f"coord:{jn.get('appJoint')}")
            if want is not None and k == "hinge":
                coord = max(coord, abs((np.degrees(d.qpos[a]) - want + 180.0) % 360.0 - 180.0))
            elif want is not None and k == "slide":
                coord = max(coord, abs(1000 * d.qpos[a] - want))
            elif k.startswith("ball_"):
                xyz = balls.setdefault(jn["child"], ball_xyz(Rrel))
                d.qpos[a] = xyz["xyz".index(k[-1])]
        mujoco.mj_kinematics(m, d)
        for lname, body in links.items():
            b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, lname)
            if b < 0:
                raise KeyError(f"URDF link {lname!r} not loaded")
            f = np.array(ref["map"]["mjBodies"][lname]["frame"], float)
            X = 1000 * d.xpos[b]
            R = d.xmat[b].reshape(3, 3)
            for s in sites.values():
                if s["body"] != body or not s.get("point"):
                    continue
                want = np.array(step["points"][body][s["point"]], float)
                worst = max(worst, np.linalg.norm(X + R @ (np.array(s["pos"], float) - f) - want))
    return {"pos": worst, "links": len(links), "coord": coord, "parsed": parsed}


# ---------------------------------------------------------------------------

def model_size(ref):
    pts = [s["pos"] for s in ref["map"]["sites"].values()]
    if not pts:
        return 1.0
    p = np.array(pts, float)
    return max(1.0, float(np.linalg.norm(p.max(0) - p.min(0))))


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    files = sorted(glob.glob(os.path.join(argv[1], "*.json")))
    if not files:
        print("no reference files found")
        return 2
    failed = 0
    for jf in files:
        ref = json.load(open(jf))
        base = jf[:-5]
        rid = ref["id"]
        size = model_size(ref)
        try:
            r = check_mjcf(base + ".xml", ref, size)
            ok = r["pos"] <= POS_TOL * size and r["con"] <= CON_TOL * size and r["rod"] <= CON_TOL * size and r["rot"] < 1e-4 and r["coord"] < 1e-6 and r["warnings"] == 0
            failed += not ok
            print(
                f"{rid:12s} pose     {'PASS' if ok else 'FAIL'}  largest site error {r['pos']:.3e} mm, constraint residual {r['con']:.3e} mm"
                f" / {r['rot']:.1e} deg, rod length error {r['rod']:.3e} mm, joint coordinate vs app {r['coord']:.1e} deg or mm (model size {size:.0f} mm, {len(ref['steps'])} steps, warnings {r['warnings']})"
            )
            if "eq" in r:
                ok = r["eq"] <= EQ_TOL and r["ft"] <= 1e-9 * max(1.0, size)
                failed += not ok
                print(
                    f"{rid:12s} statics  {'PASS' if ok else 'FAIL'}  equilibrium residual {r['eq']:.3e} of the applied forces"
                    f" (with controls at zero: {r['eq0'][0]:.2e} to {r['eq0'][1]:.2e}; {r['free']} free motions; xfrc_applied vs mj_applyFT {r['ft']:.1e})"
                )
            else:
                print(f"{rid:12s} statics  SKIP  the model has a timed motion or no balanced step")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"{rid:12s} mjcf     FAIL  {type(e).__name__}: {e}")
        try:
            u = check_urdf(base + ".urdf", ref, size)
            ok = u["pos"] <= URDF_TOL * size and u["coord"] < 1e-6
            failed += not ok
            print(f"{rid:12s} urdf     {'PASS' if ok else 'FAIL'}  largest point error {u['pos']:.3e} mm over {u['links']} links, joint coordinate vs app {u['coord']:.1e} deg or mm; {u['parsed']}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"{rid:12s} urdf     FAIL  {type(e).__name__}: {e}")
    print("all checks passed" if failed == 0 else f"{failed} checks failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
