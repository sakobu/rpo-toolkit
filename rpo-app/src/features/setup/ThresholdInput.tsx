import { type ChangeEvent, useMemo, useState } from 'react';

import { match } from '@railway-ts/pipelines/result';
import { validate } from '@railway-ts/pipelines/schema';

import { phaseDetails } from '@/domain/missionPhase';
import { proximityConfigSchema, ROE_THRESHOLD_MIN } from '@/features/setup/proximityConfig';
import { selectProximityConfig, usePlanner } from '@/stores/planner';
import { FieldErrorContext } from '@/ui/FieldErrorContext';
import { Input } from '@/ui/Input';
import { formatDistanceKm } from '@/utils/format';
import { getEngineConstants } from '@/wasm/constants';

export function ThresholdInput() {
  const setConfig = usePlanner((s) => s.setProximityConfig);
  const threshold = usePlanner((s) => selectProximityConfig(s.proximityConfig).roe_threshold);
  const chiefSmaKm = usePlanner((s) =>
    s.classification.status === 'ok'
      ? phaseDetails(s.classification.phase).chief_elements.a_km
      : null,
  );
  const schema = useMemo(() => proximityConfigSchema(), []);
  const {
    roe_threshold_default: defaultThreshold,
    linearization_perturbation_bound: maxThreshold,
  } = getEngineConstants();
  const [draft, setDraft] = useState<string>(() =>
    String(selectProximityConfig(usePlanner.getState().proximityConfig).roe_threshold),
  );
  const [error, setError] = useState<string | undefined>(undefined);

  const handleChange = (e: ChangeEvent<HTMLInputElement>) => {
    const raw = e.target.value;
    setDraft(raw);

    if (raw.trim() === '') {
      setError('δr/r threshold is required');
      return;
    }

    const parsed = Number(raw);
    match(validate({ roe_threshold: parsed }, schema), {
      ok: (config) => {
        setConfig(config);
        setError(undefined);
      },
      err: (errors) => {
        setError(errors[0]?.message ?? 'Invalid threshold');
      },
    });
  };

  return (
    <div className="flex flex-col gap-1">
      <div className="flex flex-wrap items-baseline gap-3">
        <label htmlFor="roe-threshold" className="text-xs text-text-muted">
          δr/r threshold
        </label>
        <FieldErrorContext value={error}>
          <Input
            id="roe-threshold"
            type="number"
            min={ROE_THRESHOLD_MIN}
            max={maxThreshold}
            step="0.0001"
            value={draft}
            onChange={handleChange}
            className="w-32"
          />
        </FieldErrorContext>
        {!error ? (
          <span className="font-mono text-xs text-text-dim">
            {chiefSmaKm !== null
              ? `= ${formatDistanceKm(threshold * chiefSmaKm)} for this chief · `
              : ''}
            default {defaultThreshold}
          </span>
        ) : null}
      </div>
      {error ? (
        <span role="alert" className="font-mono text-xs text-signal-abort">
          {error}
        </span>
      ) : (
        <p className="max-w-prose text-xs text-text-dim">
          Largest difference between the two orbits that still counts as proximity: height
          (semi-major axis), eccentricity or inclination. Distance ahead or behind on the same orbit
          does not count.
        </p>
      )}
    </div>
  );
}
