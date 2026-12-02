import { RoutePath } from '@app/constants/const/navigation.const';
import {
  CommandAction,
  CommandStatus,
  DashboardPage,
} from '@app/constants/interfaces/command.interface';

// Same limit as the backend's MAX_INSTRUCTION_LENGTH.
export const MAX_INSTRUCTION_LENGTH = 300;

export const ALL_ROBOTS_LABEL = 'tous les robots';

export const ACTION_LABEL: Record<CommandAction, string> = {
  [CommandAction.StartMission]: 'Démarrer la mission',
  [CommandAction.StopMission]: 'Arrêter',
  [CommandAction.ReturnToBase]: 'Retour à la base',
  [CommandAction.Identify]: "S'identifier",
  [CommandAction.Wait]: 'Attendre',
  [CommandAction.OpenPage]: 'Ouvrir la page',
};

export const PAGE_ROUTE = new Map<DashboardPage, RoutePath>([
  [DashboardPage.Home, RoutePath.Home],
  [DashboardPage.RobotStats, RoutePath.RobotStats],
  [DashboardPage.Missions, RoutePath.Missions],
  [DashboardPage.History, RoutePath.History],
  [DashboardPage.Analysis, RoutePath.Analysis],
  [DashboardPage.Maps, RoutePath.Cartes],
]);

export const PAGE_LABEL = new Map<DashboardPage, string>([
  [DashboardPage.Home, 'Accueil'],
  [DashboardPage.RobotStats, 'Robot Stats'],
  [DashboardPage.Missions, 'Missions'],
  [DashboardPage.History, 'Historique'],
  [DashboardPage.Analysis, 'Analyses'],
  [DashboardPage.Maps, 'Cartes'],
]);

export const STEP_STATUS_LABEL: Record<CommandStatus, string> = {
  [CommandStatus.Running]: 'en cours…',
  [CommandStatus.Done]: 'fait',
  [CommandStatus.Failed]: 'échec',
  [CommandStatus.Cancelled]: 'annulé',
  [CommandStatus.Finished]: 'fait',
};

export const PLAN_STATUS_LABEL: Record<CommandStatus, string> = {
  [CommandStatus.Running]: 'Plan en cours…',
  [CommandStatus.Done]: 'Plan terminé',
  [CommandStatus.Failed]: 'Plan interrompu',
  [CommandStatus.Cancelled]: 'Plan annulé : mission arrêtée',
  [CommandStatus.Finished]: 'Plan terminé',
};
