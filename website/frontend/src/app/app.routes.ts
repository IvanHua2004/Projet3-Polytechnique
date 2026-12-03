import { Routes } from '@angular/router';
import { RoutePath } from '@app/constants/const/navigation.const';
import { AnalysisPage } from './pages/analysis-page/analysis-page';
import { MainPage } from './pages/main-page/main-page';
import { MissionHistoryPage } from './pages/mission-history-page/mission-history-page';
import { RobotStatsPage } from './pages/robot-stats-page/robot-stats-page';
import { CartePage } from './pages/carte-page/carte-page';
import { PatrolPage } from './pages/patrol-page/patrol-page';

export const routes: Routes = [
  { path: RoutePath.Home, component: MainPage },
  { path: RoutePath.Missions, component: MissionHistoryPage },
  { path: RoutePath.History, redirectTo: RoutePath.Missions },
  { path: RoutePath.Analysis, component: AnalysisPage },
  { path: RoutePath.RobotStats, component: RobotStatsPage },
  { path: RoutePath.Cartes, component: CartePage },
  { path: RoutePath.Patrol, component: PatrolPage },
];
