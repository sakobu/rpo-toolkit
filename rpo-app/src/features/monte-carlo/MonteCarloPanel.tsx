import { useForm } from '@railway-ts/use-form';

import { SidePanel } from '@/chrome/SidePanel';
import { buildRunMcMsg } from '@/features/runs/requests';
import { RunStatus } from '@/features/runs/RunStatus';
import { StartOffsetWarning } from '@/features/runs/StartOffsetWarning';
import { useRunReadiness } from '@/features/runs/useRunReadiness';
import { readFormDraft, useSaveFormDraft } from '@/stores/formDrafts';
import { trackRun, useRuns } from '@/stores/runs';
import { ActionButton } from '@/ui/ActionButton';
import { FormField } from '@/ui/FormField';
import { Input } from '@/ui/Input';
import { Label } from '@/ui/Label';
import { SegControl } from '@/ui/SegControl';
import { send } from '@/ws/client';
import { nextRequestId } from '@/ws/wsProtocol';

import {
  MC_EXECUTION_FIELDS,
  MC_FIELD_LABELS,
  MC_MODE_LABELS,
  MC_MODE_NOTES,
  MC_MODE_VALUES,
  MC_NAVIGATION_FIELDS,
  MC_RUN_FIELDS,
  MONTE_CARLO_REQUEST_DEFAULTS,
  type MonteCarloFormValues,
  type MonteCarloNumericField,
  monteCarloRequestSchema,
} from './monteCarloRequest';

const FORM_ID = 'monte-carlo-form';

export function MonteCarloPanel() {
  const run = useRuns((s) => s.mc);
  const readiness = useRunReadiness('mc');
  const running = run.status === 'running';

  const form = useForm<MonteCarloFormValues>(monteCarloRequestSchema, {
    initialValues: readFormDraft('mc', MONTE_CARLO_REQUEST_DEFAULTS),
    validationMode: 'live',
    onSubmit: (values) => {
      if (readiness.status !== 'ready') return;
      const requestId = nextRequestId();
      const msg = buildRunMcMsg(requestId, readiness.inputs, values);
      void trackRun('mc', requestId, (onProgress) => send(msg, { onProgress }));
    },
  });

  useSaveFormDraft('mc', form.values);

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
    <SidePanel
      title="Stress the plan"
      intro="Fly the plan many times with random errors."
      footer={
        <>
          <ActionButton
            form={FORM_ID}
            disabled={running || !form.isValid}
            blockedReason={!running && readiness.status === 'blocked' ? readiness.reason : null}
          >
            {run.status === 'done' ? 'Run again' : 'Run Monte Carlo'}
          </ActionButton>
        </>
      }
    >
      <StartOffsetWarning />
      <form
        id={FORM_ID}
        onSubmit={(e) => void form.handleSubmit(e)}
        className="flex flex-col gap-2"
      >
        <div role="group" aria-label="Monte Carlo mode" className="flex gap-0.5 text-xs">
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
        <p className="text-xs leading-relaxed text-text-dim">{MC_MODE_NOTES[form.values.mode]}</p>
        <div className="grid grid-cols-2 items-end gap-1.5">{MC_RUN_FIELDS.map(renderField)}</div>
        <Label>Navigation error (1σ per RIC axis)</Label>
        <div className="grid grid-cols-2 items-end gap-1.5">
          {MC_NAVIGATION_FIELDS.map(renderField)}
        </div>
        <Label>Burn execution and deputy (1σ)</Label>
        <div className="grid grid-cols-2 items-end gap-1.5">
          {MC_EXECUTION_FIELDS.map(renderField)}
        </div>
      </form>
      <RunStatus runKey="mc" run={run} />
    </SidePanel>
  );
}
