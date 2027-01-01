// Scene units are meters.

export const GRID_COLORS = {
  cell: '#1a3d5c',
  section: '#2a5478',
} as const;

export const GRID_LABEL_COLOR = '#4a6a8a';

export const AXES = {
  R: { color: '#20df80', label: 'R' },
  I: { color: '#ff2060', label: 'I' },
  C: { color: '#2080ff', label: 'C' },
} as const;

// Corner axis gizmo (drei GizmoHelper). Values are in the gizmo's local viewport,
// not world meters.
export const AXES_GIZMO = {
  lineLength: 0.8,
  lineWidth: 3,
  sphereRadius: 0.15,
  hitRadius: 0.24,
  hoverScale: 1.25,
  sphereSegments: 16,
  labelFontSize: 0.15,
  labelColor: '#000000',
  scale: 55,
  // Room below for a head that points down.
  margin: [80, 88],
} as const satisfies { margin: [number, number] } & Record<string, unknown>;

export const ORBIT_CONTROLS = {
  enableDamping: true,
} as const;

// Celestial leader-line tints. Hex mirrors @theme tokens in src/index.css:
//   EARTH → --color-viz-nominal
//   SUN   → --color-viz-numerical
//   MOON  → --color-text-muted
export const CELESTIAL_TINTS = {
  earth: '#4ade80',
  sun: '#fb923c',
  moon: '#9099ad',
} as const;

// Celestial leader-line styling. Length and opacity both fall off with
// log10(distance_km), so a chief in LEO renders Earth as a short bright line
// and the Sun as a long faint line — the order encodes proximity at a glance.
// Range bracketed to comfortably cover LEO chief altitude (~7e3 km) through
// the Sun (~1.5e8 km) with margin on both ends. Length ratios are fractions
// of the full grid side (extentM), so lengthRatioFar must stay ≲ 0.5 to keep
// the farthest tip inside the visible ±extentM/2 viewport.
export const CELESTIAL_INDICATOR = {
  lineWidth: 0.5,
  iconSizePx: 20,
  iconStrokeWidth: 1.5,
  labelOffsetRatio: 0,
  logKmMin: 3.5,
  logKmMax: 8.5,
  lengthRatioNear: 0.15,
  lengthRatioFar: 0.5,
  opacityNear: 0.85,
  opacityFar: 0.35,
  // Icon sits one notch brighter than its leader line so far bodies (Sun) don't
  // fade to invisible at the line's opacityFar.
  iconOpacityBias: 0.2,
} as const;

// Planned trajectory. Hex mirrors @theme tokens in src/index.css:
//   PATH     → --color-viz-analytical
//   FREE_DRIFT → --color-viz-free-drift
//   BURN     → --color-viz-numerical
//   WAYPOINT → --color-accent
//   WAYPOINT_ACTIVE → --color-text
//   START    → --color-text-muted
//   POCA     → --color-signal-hold
//   KEEP_OUT → --color-signal-abort
//   COLA     → --color-signal-go
//   SHADOW   → --color-viz-shadow
//   FLOWN    → --color-viz-flown
export const PLAN_COLORS = {
  path: '#60a5fa',
  freeDrift: '#f43f5e',
  burn: '#fb923c',
  waypoint: '#4fd1c5',
  waypointActive: '#e6e9ef',
  start: '#a8b1c4',
  poca: '#f5a524',
  keepOut: '#f43f5e',
  cola: '#4ade80',
  // The same green, darker: suggested, not part of the plan.
  colaSuggested: '#2c8f56',
  shadow: '#8b5cf6',
  flown: '#ffffff',
} as const;

export const PLAN_LINE_WIDTH_PX = 2;
// Dashed, so the plan stays visible where the two lines coincide.
export const FLOWN_LINE_WIDTH_PX = 2;
export const FLOWN_SEGMENTS_PER_LEG = 200;

export const FREE_DRIFT_LINE_WIDTH_PX = 1;
export const FREE_DRIFT_LINE_OPACITY = 0.7;
export const KEEP_OUT_OPACITY = 0.12;
export const KEEP_OUT_VIOLATED_OPACITY = 0.3;
export const KEEP_OUT_SEGMENTS = 16;

// Drawn as a halo around the path, so the path color stays readable.
export const SHADOW_LINE_WIDTH_PX = 7;
export const SHADOW_LINE_OPACITY = 0.45;

export const ELLIPSOIDS_PER_LEG = 4;
export const ELLIPSOID_SEGMENTS = 32;
export const ELLIPSOID_OPACITY = 0.1;

// Marker sizes as fractions of one grid section, so they hold their on-screen
// size as the grid scales.
export const PLAN_MARKER_RATIOS = {
  waypointRadius: 0.06,
  waypointGrabRadius: 0.14,
  startRadius: 0.045,
  pocaRadius: 0.045,
  legPocaRadius: 0.03,
  // Invisible and larger than the marker, so it is easy to point at.
  hoverRadius: 0.09,
  flownRadius: 0.03,
  flownDash: 0.06,
  // The longest burn of the plan. The others are in proportion to it.
  burnMaxLength: 0.9,
  burnHeadLength: 0.14,
  // Head width to head length, and the largest part of an arrow that is head.
  burnHeadAspect: 0.57,
  burnHeadMaxShare: 0.4,
  labelOffset: 0.16,
} as const;

// Burns below this fraction of the longest one are too short to draw as an arrow.
// The tooltip of the waypoint still has them.
export const BURN_MIN_SHOWN_RATIO = 0.02;

// A shift-click that travels further than this is a pan, not a placement. A
// waypoint has to be dragged further than this before it moves.
export const PLACEMENT_MAX_DRAG_PX = 4;
// Placed and dragged waypoints snap to this fraction of a grid section.
export const PLACEMENT_SNAP_RATIO = 0.05;
