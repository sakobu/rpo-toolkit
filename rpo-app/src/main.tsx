import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';

import { match } from '@railway-ts/pipelines/result';

import App from './app/App.tsx';
import { restoreMission } from './stores/savedMission.ts';
import { wasmReady } from './wasm/init.ts';
import { WasmGate } from './wasm/WasmGate.tsx';

import './index.css';

// Registered before the gate mounts, so the mission is back before the first render.
void wasmReady.then((result) => match(result, { ok: restoreMission, err: () => undefined }));

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <WasmGate>
      <App />
    </WasmGate>
  </StrictMode>,
);
