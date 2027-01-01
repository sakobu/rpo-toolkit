// Abramowitz and Stegun 7.1.26, absolute error below 1.5e-7.
function erf(x: number): number {
  const t = 1 / (1 + 0.3275911 * Math.abs(x));
  const poly =
    t *
    (0.254829592 + t * (-0.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429))));
  const magnitude = 1 - poly * Math.exp(-x * x);
  return x < 0 ? -magnitude : magnitude;
}

/// Probability that a normal variable falls within `halfWidth` of zero.
export function probabilityWithin(mean: number, sigma: number, halfWidth: number): number {
  if (sigma <= 0) return Math.abs(mean) <= halfWidth ? 1 : 0;
  const scale = sigma * Math.SQRT2;
  return Math.max(0, (erf((halfWidth - mean) / scale) - erf((-halfWidth - mean) / scale)) / 2);
}
