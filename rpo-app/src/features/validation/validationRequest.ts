import * as S from '@railway-ts/pipelines/schema';

export const SAMPLES_PER_LEG_MIN = 1;
export const SAMPLES_PER_LEG_MAX = 500;

export const validationRequestSchema = S.object({
  samples_per_leg: S.required(
    S.chain(
      S.parseNumber('Samples must be a number'),
      S.integer('Samples must be a whole number'),
      S.between(
        SAMPLES_PER_LEG_MIN,
        SAMPLES_PER_LEG_MAX,
        `Samples must be ${SAMPLES_PER_LEG_MIN}–${SAMPLES_PER_LEG_MAX}`,
      ),
    ),
  ),
});

export type ValidationFormValues = S.InferSchemaType<typeof validationRequestSchema>;

export const VALIDATION_REQUEST_DEFAULTS: ValidationFormValues = { samples_per_leg: 50 };
