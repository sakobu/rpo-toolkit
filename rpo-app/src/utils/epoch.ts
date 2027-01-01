/// Milliseconds since 1970 for an engine epoch such as
/// `2024-01-01T00:00:00.123456789 UTC`. Date parsing is only specified to
/// milliseconds, so finer digits are dropped.
export function epochToMs(epoch: string): number {
  return Date.parse(epoch.replace(/(\.\d{3})\d+/, '$1').replace(/ UTC$/, 'Z'));
}

export function secondsBetween(start: string, end: string): number {
  return (epochToMs(end) - epochToMs(start)) / 1000;
}
