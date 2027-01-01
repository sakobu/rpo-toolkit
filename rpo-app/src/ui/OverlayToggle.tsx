import { Label } from './Label';
import { SegControl } from './SegControl';

/** Shows or hides one thing drawn in the 3D view. */
export function OverlayToggle({
  label,
  shown,
  onToggle,
}: {
  label: string;
  shown: boolean;
  onToggle: () => void;
}) {
  return (
    <div className="flex items-center justify-between">
      <Label>{label}</Label>
      <div className="text-xs">
        <SegControl active={shown} onClick={onToggle}>
          {shown ? 'Shown' : 'Hidden'}
        </SegControl>
      </div>
    </div>
  );
}
