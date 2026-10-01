import { NavTab } from '@app/constants/interfaces/nav-tab.interface';

export const ROUTE_PATH = {
  home: '',
  robotStats: 'robot-stats',
  missions: 'missions',
  cartes: 'cartes',
} as const;

export const NAV_TABS: NavTab[] = [
  {
    label: 'Robot Stats',
    icon: 'robot',
    description: "Suivez l'état et les performances de vos robots en temps réel",
    route: `/${ROUTE_PATH.robotStats}`,
  },
  {
    label: 'Missions',
    icon: 'target',
    description: 'Gérez et assignez les missions à votre flotte robotique',
    route: `/${ROUTE_PATH.missions}`,
  },
  {
    label: 'Cartes',
    icon: 'map',
    description: 'Visualisez la position de vos robots sur la carte interactive',
    route: `/${ROUTE_PATH.cartes}`,
  },
];
