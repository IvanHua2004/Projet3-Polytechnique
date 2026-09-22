import { ContractState } from '@app/constants/types/contract-state.type';

export interface StateUpdate {
  id: string;
  state: ContractState;
}
