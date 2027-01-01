import * as S from '@railway-ts/pipelines/schema';

export function boundedNumber(min: number, max: number, message: string) {
  return S.chain(
    S.parseNumber('Must be a number'),
    S.finite('Must be finite'),
    S.between(min, max, message),
  );
}
