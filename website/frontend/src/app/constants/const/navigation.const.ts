import { NavTab } from '@app/constants/interfaces/nav-tab.interface';
import { TabIcon } from '@app/constants/types/tab-icon.type';

export enum RoutePath {
  Home = '',
  RobotStats = 'robot-stats',
  Missions = 'missions',
  History = 'historique',
  Analysis = 'analyses',
  Cartes = 'cartes',
}

export const NAV_TABS: NavTab[] = [
  {
    label: 'Robot Stats',
    icon: TabIcon.Robot,
    description: "Suivez l'état et les performances de vos robots en temps réel",
    route: `/${RoutePath.RobotStats}`,
  },
  {
    label: 'Historique',
    icon: TabIcon.History,
    description: 'Consultez les missions passées et les événements de vos robots',
    route: `/${RoutePath.History}`,
  },
  {
    label: 'Analyses',
    icon: TabIcon.Chart,
    description: 'Comparez les missions terminées : vitesse d\'exploration et autonomie',
    route: `/${RoutePath.Analysis}`,
  },
  {
    label: 'Missions',
    icon: TabIcon.Target,
    description: 'Gérez et assignez les missions à votre flotte robotique',
    route: `/${RoutePath.Missions}`,
  },
  {
    label: 'Cartes',
    icon: TabIcon.Map,
    description: 'Visualisez la position de vos robots sur la carte interactive',
    route: `/${RoutePath.Cartes}`,
  },
];
