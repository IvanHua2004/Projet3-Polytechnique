import { Routes } from '@angular/router';
import { ROUTE_PATH } from '@app/constants/const/navigation.const';
import { MainPage } from './pages/main-page/main-page';
import { MissionPage } from './pages/mission-page/mission-page';
import { RobotStatsPage } from './pages/robot-stats-page/robot-stats-page';
import { CartePage } from './pages/carte-page/carte-page';

export const routes: Routes = [
  { path: ROUTE_PATH.home, component: MainPage },
  { path: ROUTE_PATH.missions, component: MissionPage },
  { path: ROUTE_PATH.robotStats, component: RobotStatsPage },
  { path: ROUTE_PATH.cartes, component: CartePage },
];
