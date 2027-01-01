import { useLocation } from 'react-router';
import { GripHorizontal } from 'lucide-react';

import { HUD_WIDTH_CLASS } from '@/chrome/constants';
import { ConnectionIndicator } from '@/chrome/hud/ConnectionIndicator';
import { FarFieldReadout } from '@/chrome/hud/FarFieldReadout';
import { HUDCollapsed } from '@/chrome/hud/HUDCollapsed';
import { ProximityReadout } from '@/chrome/hud/ProximityReadout';
import { PanelHeader } from '@/chrome/PanelHeader';
import { useHotkey } from '@/hooks/useHotkey';
import { useUI } from '@/stores/ui';
import { Caps } from '@/ui/Caps';
import { Chip } from '@/ui/Chip';

export function HUD() {
  const hud = useUI((s) => s.hud);
  const cycleHud = useUI((s) => s.cycleHud);
  const hide = useUI((s) => s.hide);
  const hudReadoutFrame = useUI((s) => s.hudReadoutFrame);
  const setHudReadoutFrame = useUI((s) => s.setHudReadoutFrame);
  const { pathname } = useLocation();
  const isFarField = pathname.startsWith('/far-field');

  useHotkey('h', cycleHud);

  if (hud === 'hidden') return null;
  if (hud === 'collapsed') return <HUDCollapsed />;

  return (
    <aside
      className={`pointer-events-auto fixed top-4 right-4 z-30 ${HUD_WIDTH_CLASS} rounded-xs border border-border bg-surface-1/85 backdrop-blur-sm`}
    >
      <PanelHeader
        leading={<GripHorizontal size={14} strokeWidth={1.5} />}
        label={<Caps>hud</Caps>}
        meta={
          <span className="flex items-center gap-1">
            <ConnectionIndicator />
            <Chip tone="muted">{isFarField ? 'ECI' : 'RIC'}</Chip>
          </span>
        }
        onCollapse={cycleHud}
        onHide={() => hide('hud')}
        collapseLabel="collapse hud"
        hideLabel="hide hud"
      />
      <div className="flex flex-col gap-2 px-3 py-3">
        {isFarField ? (
          <FarFieldReadout />
        ) : (
          <ProximityReadout frame={hudReadoutFrame} onFrameChange={setHudReadoutFrame} />
        )}
      </div>
    </aside>
  );
}
