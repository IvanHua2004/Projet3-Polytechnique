import { ContractState } from '@app/constants/types/contract-state.type';
import { SafetyCause } from '@app/constants/types/safety-cause.type';

export type AlertEventName = `ALERT_${SafetyCause}`;

// What a mission's log holds: the states its robots went through and the alerts they raised.
export type MissionEventName = ContractState | AlertEventName | 'TRAJECTORY_BLOCKED';
