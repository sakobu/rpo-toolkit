import { createBrowserRouter, Navigate } from 'react-router';

import { STEP_PATHS } from '@/stores/steps';

import { MissionView } from './views/MissionView';
import { SetupView } from './views/SetupView';
import { Shell } from './views/Shell';

// The mission steps share one element, so the 3D view stays mounted between them.
export const router = createBrowserRouter([
  {
    Component: Shell,
    children: [
      { path: STEP_PATHS.setup, Component: SetupView },
      {
        Component: MissionView,
        children: [STEP_PATHS.xfr, STEP_PATHS.px, STEP_PATHS.val, STEP_PATHS.mc].map((path) => ({
          path,
          element: null,
        })),
      },
      { path: '*', element: <Navigate to={STEP_PATHS.setup} replace /> },
    ],
  },
]);
