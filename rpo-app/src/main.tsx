import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';

import App from './app/App.tsx';
import { WasmGate } from './wasm/WasmGate.tsx';

import './index.css';

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <WasmGate>
      <App />
    </WasmGate>
  </StrictMode>,
);
