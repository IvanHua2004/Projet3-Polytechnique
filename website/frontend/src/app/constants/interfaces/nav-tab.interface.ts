import { TabIcon } from '@app/constants/types/tab-icon.type';

export interface NavTab {
  label: string;
  icon: TabIcon;
  description: string;
  route: string;
}
