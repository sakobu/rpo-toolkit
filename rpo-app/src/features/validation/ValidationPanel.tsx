import { useForm } from '@railway-ts/use-form';

import { buildValidateMsg } from '@/features/runs/requests';
import { RunButton } from '@/features/runs/RunButton';
import { RunStatus } from '@/features/runs/RunStatus';
import { StartOffsetWarning } from '@/features/runs/StartOffsetWarning';
import { useRunReadiness } from '@/features/runs/useRunReadiness';
import { trackRun, useRuns } from '@/stores/runs';
import { FormField } from '@/ui/FormField';
import { Input } from '@/ui/Input';
import { send } from '@/ws/client';
import { nextRequestId } from '@/ws/wsProtocol';

import { ValidationReportView } from './ValidationReportView';
import {
  SAMPLES_PER_LEG_MAX,
  SAMPLES_PER_LEG_MIN,
  VALIDATION_REQUEST_DEFAULTS,
  type ValidationFormValues,
  validationRequestSchema,
} from './validationRequest';

export function ValidationPanel() {
  const run = useRuns((s) => s.val);
  const readiness = useRunReadiness('val');
  const running = run.status === 'running';

  const form = useForm<ValidationFormValues>(validationRequestSchema, {
    initialValues: VALIDATION_REQUEST_DEFAULTS,
    validationMode: 'live',
    onSubmit: (values) => {
      if (readiness.status !== 'ready') return;
      const requestId = nextRequestId();
      const msg = buildValidateMsg(requestId, readiness.inputs, values);
      void trackRun('val', requestId, (onProgress) => send(msg, { onProgress }));
    },
  });

  return (
    <div className="flex flex-col gap-2.5">
      <StartOffsetWarning />
      <form onSubmit={(e) => void form.handleSubmit(e)} className="flex flex-col gap-2">
        <FormField label="Samples / leg" name="samples_per_leg" form={form} idPrefix="val">
          <Input
            type="number"
            min={SAMPLES_PER_LEG_MIN}
            max={SAMPLES_PER_LEG_MAX}
            step={1}
            disabled={running}
            {...form.getFieldProps('samples_per_leg')}
            id="val-samples_per_leg"
          />
        </FormField>
        <RunButton
          label={run.status === 'done' ? 'validate again' : 'run validation'}
          disabled={!form.isValid}
          blockedReason={!running && readiness.status === 'blocked' ? readiness.reason : null}
        />
      </form>
      <RunStatus runKey="val" run={run} />
      {run.status === 'done' ? (
        <ValidationReportView report={run.report} elapsedMs={run.elapsedMs} />
      ) : null}
    </div>
  );
}
