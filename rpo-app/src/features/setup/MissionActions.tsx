import { useState } from 'react';

import { useConfig } from '@/stores/configuration';
import { clearMission } from '@/stores/savedMission';
import { InlineActionButton } from '@/ui/InlineActionButton';

import { loadSample, SAMPLES } from './samples';

/** Ways to fill or empty the whole mission at once. */
export function MissionActions() {
  const [confirming, setConfirming] = useState(false);
  const hasState = useConfig(
    (s) => s.chiefState.status === 'loaded' || s.deputyState.status === 'loaded',
  );

  return (
    <div className="flex flex-wrap items-center justify-between gap-3">
      <p className="text-sm text-text-muted">
        Open a demo mission, load a state file for each spacecraft below, or start from a sample.
        Your mission is saved in this browser.
      </p>
      <div className="flex items-center gap-2">
        {SAMPLES.map(({ label, deputyFile }) => (
          <InlineActionButton
            key={deputyFile}
            label={label}
            onClick={() => void loadSample(deputyFile)}
          />
        ))}
        {hasState && !confirming ? (
          <InlineActionButton label="Start over" tone="abort" onClick={() => setConfirming(true)} />
        ) : null}
        {confirming ? (
          <>
            <InlineActionButton label="Clear everything" tone="abort" onClick={clearMission} />
            <InlineActionButton label="Keep" onClick={() => setConfirming(false)} />
          </>
        ) : null}
      </div>
    </div>
  );
}
