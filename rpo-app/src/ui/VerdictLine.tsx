import type { Verdict } from '@/domain/verdict';

import { LevelIcon } from './LevelIcon';
import { LEVEL_TEXT } from './levelText';

export function VerdictLine({ verdict }: { verdict: Verdict }) {
  return (
    <span role="status" className={`flex items-start gap-2 ${LEVEL_TEXT[verdict.level]}`}>
      <span className="mt-0.5">
        <LevelIcon level={verdict.level} size={16} />
      </span>
      {verdict.text}
    </span>
  );
}
