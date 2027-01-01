import type { EclipseInterval } from 'rpo-wasm';

export type ShadowKind = 'penumbra' | 'umbra';

export type ShadowBand = {
  kind: ShadowKind;
  /// Seconds from mission start.
  startS: number;
  endS: number;
};

/// Split a shadow pass at the edges of its umbra parts.
export function passBands(
  pass: Pick<EclipseInterval, 'start' | 'end' | 'umbra'>,
  toS: (epoch: string) => number,
): ShadowBand[] {
  const endS = toS(pass.end);
  const umbra = pass.umbra.map(
    (u): ShadowBand => ({ kind: 'umbra', startS: toS(u.start), endS: toS(u.end) }),
  );
  const penumbra = [null, ...umbra].map(
    (before, i): ShadowBand => ({
      kind: 'penumbra',
      startS: before ? before.endS : toS(pass.start),
      endS: umbra[i]?.startS ?? endS,
    }),
  );
  return [...penumbra, ...umbra]
    .filter((band) => band.endS > band.startS)
    .sort((a, b) => a.startS - b.startS);
}
