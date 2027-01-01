import type { ConnectionStatus } from '@/ws/connection';
import { useConnection } from '@/ws/connection';

type Look = { label: string; dot: string };

function lookOf(status: ConnectionStatus, heartbeatWarning: boolean): Look {
  switch (status.status) {
    case 'IDLE':
      return { label: 'Server connected', dot: 'bg-signal-go' };
    case 'BUSY':
      return heartbeatWarning
        ? { label: 'Server is slow', dot: 'bg-signal-hold' }
        : { label: 'Server working', dot: 'bg-signal-info' };
    case 'CONNECTING':
      return { label: 'Connecting to server', dot: 'bg-signal-hold' };
    case 'RECONNECTING':
      return { label: 'Server offline, retrying', dot: 'bg-signal-hold' };
    case 'DISCONNECTED':
      return { label: 'Server offline', dot: 'bg-signal-abort' };
  }
}

export function ConnectionIndicator() {
  const status = useConnection((s) => s.connection);
  const warning = useConnection((s) => s.heartbeatWarning);
  const { label, dot } = lookOf(status, warning);
  return (
    <span
      role="status"
      className="flex items-center gap-2 text-xs whitespace-nowrap text-text-muted"
    >
      <span className={`size-2 rounded-full ${dot}`} aria-hidden />
      {label}
    </span>
  );
}
