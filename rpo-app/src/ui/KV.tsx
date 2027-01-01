import { Caps } from '@/ui/Caps';
import { Notation } from '@/ui/Notation';

type KVProps = {
  k: string;
  v: string;
  color?: string;
};

export function KV({ k, v, color = 'text-text' }: KVProps) {
  return (
    <div className="flex items-baseline justify-between gap-3">
      <Caps>
        <Notation>{k}</Notation>
      </Caps>
      <span className={`font-mono text-xs ${color}`}>{v}</span>
    </div>
  );
}
