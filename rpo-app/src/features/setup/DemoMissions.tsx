import { useState } from 'react';
import { useNavigate } from 'react-router';

import { match } from '@railway-ts/pipelines/result';

import { usePlanner } from '@/stores/planner';
import { selectCurrentStep, STEP_PATHS } from '@/stores/steps';
import { Callout } from '@/ui/Callout';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { Panel } from '@/ui/Panel';

import { DEMO_MISSIONS, type DemoMission, openDemoMission } from './demoMissions';

/** Complete missions that open with one click, ready to check and fly. */
export function DemoMissions() {
  const navigate = useNavigate();
  const hasWaypoints = usePlanner((s) => s.waypoints.length > 0);
  const [confirming, setConfirming] = useState<string | null>(null);
  const [error, setError] = useState<string | null>(null);

  const open = async (demo: DemoMission) => {
    match(await openDemoMission(demo), {
      ok: () => void navigate(STEP_PATHS[selectCurrentStep(usePlanner.getState())]),
      err: setError,
    });
  };

  return (
    <Panel title="Demo missions" subtitle="complete plans, checked in full physics">
      <ul className="grid gap-4 md:grid-cols-2 xl:grid-cols-4">
        {DEMO_MISSIONS.map((demo) => (
          <li key={demo.file} className="flex flex-col items-start gap-2">
            <h3 className="text-sm font-semibold text-text">{demo.title}</h3>
            <p className="flex-1 text-xs leading-relaxed text-text-muted">{demo.text}</p>
            {confirming === demo.file ? (
              <div className="flex gap-2">
                <InlineActionButton
                  label="Replace my mission"
                  tone="abort"
                  onClick={() => void open(demo)}
                />
                <InlineActionButton label="Keep" onClick={() => setConfirming(null)} />
              </div>
            ) : (
              <InlineActionButton
                label="Open"
                aria-label={`Open ${demo.title}`}
                onClick={() => (hasWaypoints ? setConfirming(demo.file) : void open(demo))}
              />
            )}
          </li>
        ))}
      </ul>
      {error === null ? null : (
        <div className="mt-3">
          <Callout tone="abort">{error}</Callout>
        </div>
      )}
    </Panel>
  );
}
