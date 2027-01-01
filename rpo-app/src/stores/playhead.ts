import { create } from 'zustand';
import { devtools } from 'zustand/middleware';

import { usePlanner } from './planner';

type PlayheadState = {
  /// Seconds from mission start, as last asked for. Replanning can shorten the
  /// mission, so read it through `useMissionMoment`, which keeps it in range.
  atS: number;
  seek: (atS: number) => void;
};

export const usePlayhead = create<PlayheadState>()(
  devtools(
    (set) => ({
      atS: 0,
      seek: (atS) => set({ atS }, false, 'seek'),
    }),
    { name: 'playhead', enabled: import.meta.env.DEV },
  ),
);

// A failed plan keeps its time, since the next edit may fix it. Losing the
// plan altogether means the next one is a different mission.
usePlanner.subscribe(
  (s) => s.missionPlan.status,
  (status) => {
    if (status === 'idle') usePlayhead.getState().seek(0);
  },
);
