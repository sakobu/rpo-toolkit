import { type ChangeEvent, useState } from 'react';

import { match } from '@railway-ts/pipelines/result';
import { validate, type Validator } from '@railway-ts/pipelines/schema';

import { FieldErrorContext } from './FieldErrorContext';
import { Input } from './Input';
import { Label } from './Label';

type NumberFieldProps = {
  id: string;
  label: string;
  value: number;
  schema: Validator<unknown, number>;
  onCommit: (value: number) => void;
  layout?: 'stacked' | 'inline';
  'aria-label'?: string;
};

/**
 * Number input that commits every valid keystroke. While the text is invalid
 * the owner keeps its last good value; leaving the field drops the invalid text
 * so what is shown always matches what is planned.
 */
export function NumberField({
  id,
  label,
  value,
  schema,
  onCommit,
  layout = 'stacked',
  'aria-label': ariaLabel,
}: NumberFieldProps) {
  // `null` = not being edited, show the committed value.
  const [draft, setDraft] = useState<string | null>(null);
  const [error, setError] = useState<string | undefined>(undefined);

  const handleChange = (e: ChangeEvent<HTMLInputElement>) => {
    const raw = e.target.value;
    setDraft(raw);
    if (raw.trim() === '') {
      setError('Required');
      return;
    }
    match(validate(raw, schema), {
      ok: (next) => {
        setError(undefined);
        onCommit(next);
      },
      err: (errors) => setError(errors[0]?.message ?? 'Invalid'),
    });
  };

  const handleBlur = () => {
    setDraft(null);
    setError(undefined);
  };

  return (
    <div className="flex min-w-0 flex-col gap-1">
      <div
        className={
          layout === 'inline' ? 'flex items-center justify-between gap-2' : 'flex flex-col gap-1'
        }
      >
        <label htmlFor={id}>
          <Label>{label}</Label>
        </label>
        <FieldErrorContext value={error}>
          <Input
            id={id}
            type="number"
            step="any"
            value={draft ?? String(value)}
            onChange={handleChange}
            onBlur={handleBlur}
            aria-label={ariaLabel}
            aria-invalid={error !== undefined}
            className={layout === 'inline' ? 'w-16' : 'w-full min-w-0'}
          />
        </FieldErrorContext>
      </div>
      {error ? (
        <span role="alert" className="font-mono text-xs text-signal-abort">
          {error}
        </span>
      ) : null}
    </div>
  );
}
