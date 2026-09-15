import { Routes } from '@angular/router';
import { MainPage } from './pages/main-page/main-page';
import { MissionPage } from './pages/mission-page/mission-page';
import { RobotStatsPage } from './pages/robot-stats-page/robot-stats-page';
import { RobotDetailPage } from './pages/robot-detail-page/robot-detail-page';
import { CartePage } from './pages/carte-page/carte-page';

export const routes: Routes = [
  { path: '', component: MainPage },
  { path: 'missions', component: MissionPage },
  { path: 'robot-stats', component: RobotStatsPage },
  { path: 'robot-stats/:id', component: RobotDetailPage },
  { path: 'cartes', component: CartePage },
];
