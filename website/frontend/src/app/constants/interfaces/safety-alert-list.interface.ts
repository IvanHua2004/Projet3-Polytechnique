import { SafetyAlert } from '@app/constants/interfaces/safety-alert.interface';

export interface SafetyAlertList {
  alerts: SafetyAlert[];
  total: number;
}
