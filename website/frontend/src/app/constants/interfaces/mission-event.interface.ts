import { ContractState } from '@app/constants/types/contract-state.type';

export interface MissionEvent {
  robot: string;
  event: ContractState;
  at: string;
}
