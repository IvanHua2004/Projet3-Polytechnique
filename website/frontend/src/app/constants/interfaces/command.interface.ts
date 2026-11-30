// Natural-language commands (R.F.21). Mirrors the backend's constants/command.py.
export enum CommandAction {
  StartMission = 'start_mission',
  StopMission = 'stop_mission',
  ReturnToBase = 'return_to_base',
  Identify = 'identify',
  Wait = 'wait',
  OpenPage = 'open_page',
}

// None for the steps that open no page.
export enum DashboardPage {
  None = '',
  Home = 'home',
  RobotStats = 'robot_stats',
  Missions = 'missions',
  History = 'history',
  Analysis = 'analysis',
  Maps = 'maps',
}

export enum CommandStatus {
  Running = 'running',
  Done = 'done',
  Failed = 'failed',
  Cancelled = 'cancelled',
  Finished = 'finished',
}

// robots empty means every robot.
export interface CommandStep {
  action: CommandAction;
  robots: string[];
  seconds: number;
  page: DashboardPage;
}

export interface CommandPlan {
  understood: boolean;
  summary: string;
  steps: CommandStep[];
}

// step is null for the plan's outcome, sent once after its last step.
export interface CommandProgress {
  step: number | null;
  status: CommandStatus;
  message: string;
}
