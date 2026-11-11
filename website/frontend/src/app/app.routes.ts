import { Routes } from '@angular/router';
import { RoutePath } from '@app/constants/const/navigation.const';
import { AnalysisPage } from './pages/analysis-page/analysis-page';
import { MainPage } from './pages/main-page/main-page';
import { MissionHistoryPage } from './pages/mission-history-page/mission-history-page';
import { MissionPage } from './pages/mission-page/mission-page';
import { RobotStatsPage } from './pages/robot-stats-page/robot-stats-page';
import { CartePage } from './pages/carte-page/carte-page';

export const routes: Routes = [
  { path: RoutePath.Home, component: MainPage },
  { path: RoutePath.Missions, component: MissionPage },
  { path: RoutePath.History, component: MissionHistoryPage },
  { path: RoutePath.Analysis, component: AnalysisPage },
  { path: RoutePath.RobotStats, component: RobotStatsPage },
  { path: RoutePath.Cartes, component: CartePage },
];
