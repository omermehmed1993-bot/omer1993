// Copies the STEP reader (occt-import-js, a build of Open CASCADE) from
// node_modules into public/occt, from where the page loads it the first time
// a STEP file is opened. It stays a separate file: it is 7.6 MB and under the
// LGPL, so it is neither bundled into the page nor kept in this repository.
import { copyFileSync, existsSync, mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = join(dirname(fileURLToPath(import.meta.url)), '..');
const from = join(root, 'node_modules', 'occt-import-js', 'dist');
const to = join(root, 'public', 'occt');
if (!existsSync(from)) {
  console.warn('occt-import-js is not installed: STEP files cannot be opened in this build (STL and OBJ still can).');
  process.exit(0);
}
mkdirSync(to, { recursive: true });
for (const file of ['occt-import-js.js', 'occt-import-js.wasm', 'license.occt-import-js.txt', 'license.occt.txt']) {
  copyFileSync(join(from, file), join(to, file));
}
