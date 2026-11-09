import { ContractState } from '@app/constants/types/contract-state.type';

export interface RobotSummary {
  id: string;
  state: ContractState;
  battery: number | null;
  distanceToHome: number | null;
}
