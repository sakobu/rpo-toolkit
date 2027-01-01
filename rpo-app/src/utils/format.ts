// Seconds is the SI/protocol unit, but UI readouts are friendlier as
// `Xh Ym Zs` — drops the seconds term on minute boundaries and the minutes
// term when the value is whole hours.
export function formatDurationShort(seconds: number): string {
  // Round before splitting, or 59.7 s would print as 60s instead of 1m.
  const totalSeconds = Math.round(seconds);
  const h = Math.floor(totalSeconds / 3600);
  const m = Math.floor((totalSeconds % 3600) / 60);
  const s = totalSeconds % 60;
  const parts: string[] = [];
  if (h > 0) parts.push(`${h}h`);
  if (m > 0 || (h > 0 && s > 0)) parts.push(`${m}m`);
  if (s > 0 || parts.length === 0) parts.push(`${s}s`);
  return parts.join(' ');
}

/// Mission clock, `HH:MM:SS`.
export function formatClock(seconds: number): string {
  const total = Math.round(seconds);
  return [Math.floor(total / 3600), Math.floor((total % 3600) / 60), total % 60]
    .map((part) => String(part).padStart(2, '0'))
    .join(':');
}

// ROE components are dimensionless; values span zero to ~1e-3. Use plain `0`
// for exact zeros (common — most components are zero for V-bar/R-bar perches),
// scientific notation when <1e-3, fixed 4-decimal otherwise.
export function formatRoeComponent(x: number): string {
  if (x === 0) return '0';
  const sign = x < 0 ? '-' : '+';
  const abs = Math.abs(x);
  if (abs < 1e-3) return `${sign}${abs.toExponential(2)}`;
  return `${sign}${abs.toFixed(4)}`;
}

type Reported = number | null | undefined;

const MISSING = '—';

// The server serializes NaN and infinities as JSON null, so report fields typed
// `number` can still arrive empty.
function isMissing(x: Reported): x is null | undefined {
  return x === null || x === undefined || !Number.isFinite(x);
}

// Proximity distances run from meters to tens of km. Below 1 km show meters.
export function formatDistanceKm(km: Reported): string {
  if (isMissing(km)) return MISSING;
  return Math.abs(km) < 1 ? `${(km * 1000).toFixed(1)} m` : `${km.toFixed(3)} km`;
}

export function formatDvKmS(kmS: Reported): string {
  return isMissing(kmS) ? MISSING : `${(kmS * 1000).toFixed(2)} m/s`;
}

// Velocity errors are far smaller than burns, so they get a finer unit.
export function formatVelocityErrorKmS(kmS: Reported): string {
  return isMissing(kmS) ? MISSING : `${(kmS * 1e6).toFixed(1)} mm/s`;
}

export function formatPercent(fraction: Reported): string {
  return isMissing(fraction) ? MISSING : `${(fraction * 100).toFixed(1)}%`;
}

export function formatNumber(x: Reported, digits = 2): string {
  return isMissing(x) ? MISSING : x.toFixed(digits);
}
