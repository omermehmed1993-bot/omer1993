import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import { App, loadSaved, type Saved } from './ui/App';
import './ui/tokens.css';
import './ui/app.css';

// When the page is hosted as a Claude artifact, `claude.hot` carries state
// across a new version of the page; elsewhere it is absent.
interface Hot {
  ready?: (start: (data: unknown) => void) => void;
  snapshot?: (get: () => unknown) => void;
  data?: unknown;
}
const hot = (window as unknown as { claude?: { hot?: Hot } }).claude?.hot;

function start(data: unknown) {
  const initial: Saved = loadSaved(data);
  createRoot(document.getElementById('root') as HTMLElement).render(
    <StrictMode>
      <App initial={initial} onSnapshot={(get) => hot?.snapshot?.(get)} />
    </StrictMode>,
  );
}

if (hot?.ready) hot.ready(start);
else start(hot?.data ?? null);
