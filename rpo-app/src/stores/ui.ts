import { create } from 'zustand';
import { devtools } from 'zustand/middleware';

const TIMELINE_DEFAULT_HEIGHT_PX = 300;

export const PROXIMITY_PLANES = ['RI', 'IC', 'RC'] as const;
export type ProximityPlane = (typeof PROXIMITY_PLANES)[number];

type UIState = {
  /// False leaves only the 3D view and the timeline.
  panelsShown: boolean;
  timelineOpen: boolean;
  timelineHeight: number;
  /// The plane facing the camera in the proximity view. Replaced on every pick,
  /// even of the same plane, so that picking it again squares the camera.
  proximityView: { plane: ProximityPlane };
  showAbortPaths: boolean;
  showUncertainty: boolean;
  showShadow: boolean;
  showFlownPath: boolean;
  togglePanels: () => void;
  toggleTimeline: () => void;
  openTimeline: () => void;
  setTimelineHeight: (height: number) => void;
  setProximityPlane: (plane: ProximityPlane) => void;
  toggleAbortPaths: () => void;
  toggleUncertainty: () => void;
  toggleShadow: () => void;
  toggleFlownPath: () => void;
};

export const useUI = create<UIState>()(
  devtools(
    (set) => ({
      panelsShown: true,
      timelineOpen: false,
      timelineHeight: TIMELINE_DEFAULT_HEIGHT_PX,
      proximityView: { plane: 'RI' },
      showAbortPaths: false,
      showUncertainty: false,
      showShadow: true,
      showFlownPath: true,
      togglePanels: () => set((s) => ({ panelsShown: !s.panelsShown }), false, 'togglePanels'),
      toggleTimeline: () =>
        set((s) => ({ timelineOpen: !s.timelineOpen }), false, 'toggleTimeline'),
      openTimeline: () => set({ timelineOpen: true }, false, 'openTimeline'),
      setTimelineHeight: (height) => set({ timelineHeight: height }, false, 'setTimelineHeight'),
      setProximityPlane: (plane) => set({ proximityView: { plane } }, false, 'setProximityPlane'),
      toggleAbortPaths: () =>
        set((s) => ({ showAbortPaths: !s.showAbortPaths }), false, 'toggleAbortPaths'),
      toggleUncertainty: () =>
        set((s) => ({ showUncertainty: !s.showUncertainty }), false, 'toggleUncertainty'),
      toggleShadow: () => set((s) => ({ showShadow: !s.showShadow }), false, 'toggleShadow'),
      toggleFlownPath: () =>
        set((s) => ({ showFlownPath: !s.showFlownPath }), false, 'toggleFlownPath'),
    }),
    { name: 'ui', enabled: import.meta.env.DEV },
  ),
);
