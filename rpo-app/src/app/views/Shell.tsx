import { Outlet } from 'react-router';

import { StepBar } from '@/chrome/StepBar';

export function Shell() {
  return (
    <div className="flex h-screen flex-col bg-bg">
      <StepBar />
      <Outlet />
    </div>
  );
}
