import { create } from 'zustand';

import { match } from '@railway-ts/pipelines/result';

import type { KeplerianElements } from 'rpo-wasm';

import { REVOLUTIONS_MAX } from '@/features/transfer/lambertRequest';
import { computeTransfer, type ComputeTransferInput } from '@/wasm/transfer';

export type CostPoint = { tofS: number; revolutions: number; dvKmS: number };

type TransferCost = {
  /// Cheapest transfer for each flight time, in order of flight time.
  points: readonly CostPoint[];
  complete: boolean;
};

export type CostSweepInput = Omit<ComputeTransferInput, 'lambert_tof_s' | 'lambert_config'> & {
  direction: ComputeTransferInput['lambert_config']['direction'];
};

const EMPTY: TransferCost = { points: [], complete: false };

export const useTransferCost = create<TransferCost>()(() => EMPTY);

const STEP_S = 300;
const SHORTEST_TOF_S = 600;
const EARTH_MU_KM3_S2 = 398_600.4418;
/// Points between two redraws. Each costs about 10 ms.
const REDRAW_EVERY = 8;

const periodS = ({ a_km }: KeplerianElements): number =>
  2 * Math.PI * Math.sqrt(a_km ** 3 / EARTH_MU_KM3_S2);

/// Past this the revolution limit keeps the deputy from circling often enough,
/// and every transfer gets expensive.
const longestTofS = (chief: KeplerianElements): number =>
  Math.ceil(((REVOLUTIONS_MAX + 1) * periodS(chief)) / STEP_S) * STEP_S;

/// The cheapest count is the number of whole orbits that fit the flight time, or
/// one less. Solving only those two keeps the sweep short.
function candidateRevolutions(tofS: number, chief: KeplerianElements): number[] {
  const whole = Math.min(REVOLUTIONS_MAX, Math.floor(tofS / periodS(chief)));
  return whole === 0 ? [0] : [whole - 1, whole];
}

function solve(input: CostSweepInput, tofS: number, revolutions: number): CostPoint[] {
  const { direction, ...transfer } = input;
  return match(
    computeTransfer({
      ...transfer,
      lambert_tof_s: tofS,
      lambert_config: { direction, revolutions },
    }),
    {
      ok: ({ lambert_dv_km_s: dvKmS, plan }): CostPoint[] =>
        plan.transfer?.feasibility.kind === 'sub_surface' ? [] : [{ tofS, revolutions, dvKmS }],
      // Not every revolution count has a solution at every flight time.
      err: (): CostPoint[] => [],
    },
  );
}

export const cheapest = (points: readonly CostPoint[]): CostPoint | null =>
  points.reduce<CostPoint | null>((best, p) => (best && best.dvKmS <= p.dvKmS ? best : p), null);

/**
 * Solve the transfer over the useful range of flight times, one at a time so the
 * page stays responsive. Returns a function that stops it.
 */
export function sweepTransferCost(input: CostSweepInput, chief: KeplerianElements): () => void {
  const count = Math.floor((longestTofS(chief) - SHORTEST_TOF_S) / STEP_S) + 1;
  const found: CostPoint[] = [];
  let timer: ReturnType<typeof setTimeout>;

  const step = (index: number) => {
    if (index === count) {
      useTransferCost.setState({ points: [...found], complete: true });
      return;
    }
    const tofS = SHORTEST_TOF_S + index * STEP_S;
    const best = cheapest(
      candidateRevolutions(tofS, chief).flatMap((revolutions) => solve(input, tofS, revolutions)),
    );
    if (best) found.push(best);
    if (index % REDRAW_EVERY === 0) useTransferCost.setState({ points: [...found] });
    timer = setTimeout(() => step(index + 1), 0);
  };

  useTransferCost.setState(EMPTY);
  timer = setTimeout(() => step(0), 0);
  return () => clearTimeout(timer);
}
