import type { Result } from '@railway-ts/pipelines/result';

import type { KeplerianElements, MeanElements, StateVector, Vec3, WasmError } from 'rpo-wasm';
import { mean_to_state, sample_orbit_eci, state_to_keplerian, state_to_mean } from 'rpo-wasm';

import { callWasm } from './error';

/// The orbit at one instant, for drawing.
export function stateToKeplerian(state: StateVector): Result<KeplerianElements, WasmError> {
  return callWasm(() => state_to_keplerian(state));
}

/// The orbit without its short-period J2 oscillation, as the planner uses it.
export function stateToMean(state: StateVector): Result<MeanElements, WasmError> {
  return callWasm(() => state_to_mean(state));
}

export function meanToState(mean: MeanElements, epoch: string): Result<StateVector, WasmError> {
  return callWasm(() => mean_to_state(mean, epoch));
}

export function sampleOrbitEci(
  elements: KeplerianElements,
  nPoints: number,
): Result<Vec3[], WasmError> {
  return callWasm(() => sample_orbit_eci(elements, nPoints));
}
