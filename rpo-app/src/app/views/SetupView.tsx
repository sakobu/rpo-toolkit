import { ConfigurationStep1 } from '@/features/setup/ConfigurationStep1';
import { ConfigurationStep2 } from '@/features/setup/ConfigurationStep2';
import { DemoMissions } from '@/features/setup/DemoMissions';
import { MissionActions } from '@/features/setup/MissionActions';
import { SetupResetNotice } from '@/features/setup/SetupResetNotice';

export function SetupView() {
  return (
    <main className="min-h-0 flex-1 overflow-y-auto">
      <div className="mx-auto flex max-w-screen-xl flex-col gap-6 p-6">
        <MissionActions />
        <DemoMissions />
        <SetupResetNotice />
        <ConfigurationStep1 />
        <ConfigurationStep2 />
      </div>
    </main>
  );
}
