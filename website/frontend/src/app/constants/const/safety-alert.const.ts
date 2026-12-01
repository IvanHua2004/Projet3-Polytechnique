import { frenchDecimal } from '@app/utils/decimal';
import { SafetyCause } from '@app/constants/types/safety-cause.type';

export const SAFETY_CAUSE_LABEL: Record<SafetyCause, string> = {
  [SafetyCause.Cliff]: 'Vide détecté devant le robot : arrêt prioritaire',
  [SafetyCause.SensorSilent]: 'Caméra de profondeur muette : déplacement bloqué',
  [SafetyCause.Fallen]: 'Chute détectée : robot en maintenance',
  [SafetyCause.Unknown]: 'Arrêt de sécurité',
};

// A mission's events are robot states; an alert among them carries this prefix.
export const ALERT_EVENT_PREFIX = 'ALERT_';

export const ALERT_TIME_FORMAT = 'HH:mm:ss';

// Alerts raised while the dashboard was not listening are fetched when it connects:
// this many at most, and none older than this.
export const ALERT_CATCH_UP_LIMIT = 5;
export const ALERT_CATCH_UP_MS = 600_000;

// Metres in the map, as the dashboard shows them.
export function formatPosition(position: { x: number; y: number }): string {
  return `(${frenchDecimal(position.x, 1)} ; ${frenchDecimal(position.y, 1)})`;
}
