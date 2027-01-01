import type { MissionPhase } from 'rpo-wasm';

/** What the engine measured, whichever regime it chose. */
export const phaseDetails = (phase: MissionPhase) =>
  'proximity' in phase ? phase.proximity : phase.far_field;
