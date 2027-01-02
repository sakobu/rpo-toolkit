import { pipe } from '@railway-ts/pipelines/composition';
import { mapWith, type Result } from '@railway-ts/pipelines/result';

import type {
  ComputeTransferOutput,
  LambertConfig,
  LambertTransfer,
  PerchGeometry,
  ProximityConfig,
  StateVector,
  TransferComputationInput,
  TransferResult,
  WasmError,
} from 'rpo-wasm';
import { compute_transfer_with_perch_design, solve_lambert_branches } from 'rpo-wasm';

import { callWasm } from './error';

export type ComputeTransferInput = {
  chief_eci: StateVector;
  deputy_eci: StateVector;
  perch: PerchGeometry;
  proximity: ProximityConfig;
  lambert_tof_s: number;
  lambert_config: LambertConfig;
};

/**
 * Compute a Lambert transfer to the requested perch, in-browser via WASM. The
 * two-body Lambert solution is corrected so the deputy reaches the perch with J2
 * acting on both spacecraft, which takes a few milliseconds. Designing a passively
 * safe perch is a separate step, see `designPerch`.
 */
export function computeTransfer(input: ComputeTransferInput): Result<TransferResult, WasmError> {
  const transferInput: TransferComputationInput = {
    chief: input.chief_eci,
    deputy: input.deputy_eci,
    perch: input.perch,
    proximity: input.proximity,
    lambert_tof_s: input.lambert_tof_s,
    lambert_config: input.lambert_config,
  };

  return pipe(
    callWasm(() => compute_transfer_with_perch_design(transferInput, undefined, 'j2')),
    mapWith((out: ComputeTransferOutput) => out.transfer),
  );
}

/**
 * Enumerate every Lambert branch up to `maxRevs`, sorted by total Δv ascending.
 *
 * Surfaces the multi-solution capability of the in-tree Izzo solver. Will be
 * wired into a future "browse transfer options" UX; for now lives at the
 * boundary so consumers can experiment.
 */
export function solveLambertBranches(
  departure: StateVector,
  arrival: StateVector,
  maxRevs: number,
): Result<LambertTransfer[], WasmError> {
  return callWasm(() => solve_lambert_branches(departure, arrival, maxRevs));
}
