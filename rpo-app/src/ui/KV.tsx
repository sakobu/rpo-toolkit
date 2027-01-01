import { Label } from '@/ui/Label';

type KVProps = {
  k: string;
  v: string;
  color?: string;
};

export function KV({ k, v, color = 'text-text' }: KVProps) {
  return (
    <div className="flex items-baseline justify-between gap-3">
      <Label>{k}</Label>
      <span className={`font-mono text-xs ${color}`}>{v}</span>
    </div>
  );
}
