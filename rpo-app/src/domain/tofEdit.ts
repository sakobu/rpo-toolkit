/**
 * Auto TOFs are solved together, so an edit at one waypoint can change the TOF of
 * another. This remembers the TOFs from before the edit, to show what it changed.
 */
export type TofEdit = {
  /// The edited waypoint, or `null` for a setting of the whole plan.
  editedId: number | null;
  /// TOF of every waypoint before the edit (s).
  beforeS: ReadonlyMap<number, number>;
};

/// Smaller changes would not show in hours and minutes.
const MIN_SHIFT_S = 60;

type Waypoint = { id: number; tof_s: number | null };
type Leg = { tof_s: number };

/// TOF of every waypoint of a solved plan (s).
export const plannedTofsS = (
  waypoints: readonly Waypoint[],
  legs: readonly Leg[],
): ReadonlyMap<number, number> =>
  new Map(waypoints.slice(0, legs.length).map(({ id }, i) => [id, legs[i].tof_s]));

// Drafts are replaced when they change, so another reference is another draft.
function editedIds(before: readonly Waypoint[], after: readonly Waypoint[]): number[] {
  const old = new Map(before.map((w) => [w.id, w]));
  const kept = new Set(after.map((w) => w.id));
  return [
    ...after.filter((w) => old.get(w.id) !== w).map((w) => w.id),
    ...before.filter((w) => !kept.has(w.id)).map((w) => w.id),
  ];
}

/**
 * The edit that leads from one list of waypoints to the next. Further changes of
 * the same waypoint, such as the steps of a drag, belong to the same edit. `null`
 * when several change at once, as when a mission is opened.
 */
export function nextTofEdit(
  current: TofEdit | null,
  before: readonly Waypoint[],
  after: readonly Waypoint[],
  plannedBeforeS: ReadonlyMap<number, number>,
): TofEdit | null {
  const edited = editedIds(before, after);
  if (edited.length > 1) return null;
  const editedId = edited[0] ?? null;
  if (current !== null && current.editedId === editedId) return current;
  return { editedId, beforeS: plannedBeforeS };
}

/// The auto TOFs that the edit changed on other waypoints, with the TOF before (s).
export function shiftedTofsS(
  edit: TofEdit | null,
  waypoints: readonly Waypoint[],
  legs: readonly Leg[],
): ReadonlyMap<number, number> {
  const nowS = plannedTofsS(waypoints, legs);
  return new Map(
    waypoints.flatMap(({ id, tof_s }) => {
      const before = edit?.beforeS.get(id);
      const now = nowS.get(id);
      const shifted =
        tof_s === null &&
        id !== edit?.editedId &&
        before !== undefined &&
        now !== undefined &&
        Math.abs(now - before) >= MIN_SHIFT_S;
      return shifted ? [[id, before] as const] : [];
    }),
  );
}
