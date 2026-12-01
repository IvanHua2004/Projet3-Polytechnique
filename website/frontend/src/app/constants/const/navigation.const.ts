import { NavTab } from '@app/constants/interfaces/nav-tab.interface';
import { TabIcon } from '@app/constants/types/tab-icon.type';

export enum RoutePath {
  Home = '',
  RobotStats = 'robot-stats',
  Missions = 'missions',
  History = 'historique',
  Analysis = 'analyses',
  Cartes = 'cartes',
  Patrol = 'patrouille',
}

export const NAV_TABS: NavTab[] = [
  {
    label: 'Robots',
    icon: TabIcon.Robot,
    description: "Suivez l'état et les performances de vos robots en temps réel",
    route: `/${RoutePath.RobotStats}`,
  },
  {
    label: 'Missions',
    icon: TabIcon.Target,
    description: 'Consultez, triez et inspectez les missions de votre flotte',
    route: `/${RoutePath.Missions}`,
  },
  {
    label: 'Analyses',
    icon: TabIcon.Chart,
    description: 'Comparez les missions terminées : vitesse d\'exploration et autonomie',
    route: `/${RoutePath.Analysis}`,
  },
  {
    label: 'Cartes',
    icon: TabIcon.Map,
    description: 'Visualisez la position de vos robots sur la carte interactive',
    route: `/${RoutePath.Cartes}`,
  },
  {
    label: 'Patrouille',
    icon: TabIcon.Camera,
    description: 'Suivez les patrouilles et les photos prises à chaque point de contrôle',
    route: `/${RoutePath.Patrol}`,
  },
];
