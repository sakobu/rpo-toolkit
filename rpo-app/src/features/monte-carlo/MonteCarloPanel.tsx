import { useForm } from '@railway-ts/use-form';

import { buildRunMcMsg } from '@/features/runs/requests';
import { RunButton } from '@/features/runs/RunButton';
import { RunStatus } from '@/features/runs/RunStatus';
import { StartOffsetWarning } from '@/features/runs/StartOffsetWarning';
import { useRunReadiness } from '@/features/runs/useRunReadiness';
import { selectMissionSlot, usePlanner } from '@/stores/planner';
import { trackRun, useRuns } from '@/stores/runs';
import { Caps } from '@/ui/Caps';
import { FormField } from '@/ui/FormField';
import { Input } from '@/ui/Input';
import { SegControl } from '@/ui/SegControl';
import { send } from '@/ws/client';
import { nextRequestId } from '@/ws/wsProtocol';

import { MonteCarloReportView } from './MonteCarloReportView';
import {
  MC_FIELD_LABELS,
  MC_MODE_LABELS,
  MC_MODE_VALUES,
  MC_RUN_FIELDS,
  MC_SIGMA_FIELDS,
  MONTE_CARLO_REQUEST_DEFAULTS,
  type MonteCarloFormValues,
  type MonteCarloNumericField,
  monteCarloRequestSchema,
} from './monteCarloRequest';

export function MonteCarloPanel() {
  const run = useRuns((s) => s.mc);
  const readiness = useRunReadiness('mc');
  const running = run.status === 'running';
  // Runs reset whenever the plan changes, so the current plan is the one flown.
  const slot = usePlanner(selectMissionSlot);

  const form = useForm<MonteCarloFormValues>(monteCarloRequestSchema, {
    initialValues: MONTE_CARLO_REQUEST_DEFAULTS,
    validationMode: 'live',
    onSubmit: (values) => {
      if (readiness.status !== 'ready') return;
      const requestId = nextRequestId();
      const msg = buildRunMcMsg(requestId, readiness.inputs, values);
      void trackRun('mc', requestId, (onProgress) => send(msg, { onProgress }));
    },
  });

  const renderField = (name: MonteCarloNumericField) => (
    <FormField key={name} label={MC_FIELD_LABELS[name]} name={name} form={form} idPrefix="mc">
      <Input
        type="number"
        step="any"
        className="w-full min-w-0"
        disabled={running}
        {...form.getFieldProps(name)}
        id={`mc-${name}`}
      />
    </FormField>
  );

  return (
    <div className="flex flex-col gap-2.5">
      <StartOffsetWarning />
      <form onSubmit={(e) => void form.handleSubmit(e)} className="flex flex-col gap-2">
        <div role="group" aria-label="Monte Carlo mode" className="flex gap-0.5 text-[10px]">
          {MC_MODE_VALUES.map((mode) => (
            <SegControl
              key={mode}
              active={form.values.mode === mode}
              disabled={running}
              onClick={() => form.setFieldValue('mode', mode)}
            >
              {MC_MODE_LABELS[mode]}
            </SegControl>
          ))}
        </div>
        <div className="grid grid-cols-2 items-end gap-1.5">{MC_RUN_FIELDS.map(renderField)}</div>
        <Caps>dispersions (1 sigma)</Caps>
        <div className="grid grid-cols-2 items-end gap-1.5">{MC_SIGMA_FIELDS.map(renderField)}</div>
        <RunButton
          label={run.status === 'done' ? 'run again' : 'run monte carlo'}
          disabled={!form.isValid}
          blockedReason={!running && readiness.status === 'blocked' ? readiness.reason : null}
        />
      </form>
      <RunStatus runKey="mc" run={run} />
      {run.status === 'done' && slot !== null ? (
        <MonteCarloReportView
          report={run.report}
          limits={slot.config.safety ?? null}
          missionDurationS={slot.mission.total_duration_s}
        />
      ) : null}
    </div>
  );
}
