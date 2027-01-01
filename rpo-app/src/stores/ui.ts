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
  showFreeDrift: boolean;
  showCovariance: boolean;
  showShadow: boolean;
  showFlownPath: boolean;
  togglePanels: () => void;
  toggleTimeline: () => void;
  openTimeline: () => void;
  setTimelineHeight: (height: number) => void;
  setProximityPlane: (plane: ProximityPlane) => void;
  toggleFreeDrift: () => void;
  toggleCovariance: () => void;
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
      showFreeDrift: false,
      showCovariance: false,
      showShadow: true,
      showFlownPath: true,
      togglePanels: () => set((s) => ({ panelsShown: !s.panelsShown }), false, 'togglePanels'),
      toggleTimeline: () =>
        set((s) => ({ timelineOpen: !s.timelineOpen }), false, 'toggleTimeline'),
      openTimeline: () => set({ timelineOpen: true }, false, 'openTimeline'),
      setTimelineHeight: (height) => set({ timelineHeight: height }, false, 'setTimelineHeight'),
      setProximityPlane: (plane) => set({ proximityView: { plane } }, false, 'setProximityPlane'),
      toggleFreeDrift: () =>
        set((s) => ({ showFreeDrift: !s.showFreeDrift }), false, 'toggleFreeDrift'),
      toggleCovariance: () =>
        set((s) => ({ showCovariance: !s.showCovariance }), false, 'toggleCovariance'),
      toggleShadow: () => set((s) => ({ showShadow: !s.showShadow }), false, 'toggleShadow'),
      toggleFlownPath: () =>
        set((s) => ({ showFlownPath: !s.showFlownPath }), false, 'toggleFlownPath'),
    }),
    { name: 'ui', enabled: import.meta.env.DEV },
  ),
);
