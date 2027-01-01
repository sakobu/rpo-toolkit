import { match, type Result } from '@railway-ts/pipelines/result';

import type { Matrix3Rows, RICState, StateVector, Vec3, WasmError } from 'rpo-wasm';
import { eci_to_ric_dcm, eci_to_ric_relative_state } from 'rpo-wasm';

import { callWasm } from './error';

export function eciToRicDcm(chief: StateVector): Result<Matrix3Rows, WasmError> {
  return callWasm(() => eci_to_ric_dcm(chief));
}

export function eciToRicRelativeState(
  chief: StateVector,
  deputy: StateVector,
): Result<RICState, WasmError> {
  return callWasm(() => eci_to_ric_relative_state(chief, deputy));
}

/// Deputy position relative to the chief, or `null` if the states are degenerate.
export function relativePositionRicKm(chief: StateVector, deputy: StateVector): Vec3 | null {
  return match(eciToRicRelativeState(chief, deputy), {
    ok: (s) => s.position_ric_km,
    err: () => null,
  });
}
