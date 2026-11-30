import { MAX_WAYPOINTS } from '@app/constants/const/trajectory.const';
import {
  CandidatePath,
  TrajectoryMode,
  TrajectoryStatus,
  Waypoint,
} from '@app/constants/interfaces/trajectory.interface';

export enum PlanPhase {
  Editing = 'EDITING',
  Computing = 'COMPUTING',
  Choosing = 'CHOOSING',
  Sending = 'SENDING',
  Following = 'FOLLOWING',
  Blocked = 'BLOCKED',
}

export interface PlanState {
  phase: PlanPhase;
  mode: TrajectoryMode;
  waypoints: Waypoint[];
  destination: Waypoint | null;
  paths: CandidatePath[];
  chosenId: string | null;
}

export type PlanEvent =
  | { type: 'setMode'; mode: TrajectoryMode }
  | { type: 'addWaypoint'; point: Waypoint }
  | { type: 'removeWaypoint'; index: number }
  | { type: 'removeLastWaypoint' }
  | { type: 'clear' }
  | { type: 'pickDestination'; point: Waypoint }
  | { type: 'pathsFound'; destination: Waypoint; paths: CandidatePath[] }
  | { type: 'pathsFailed' }
  | { type: 'choosePath'; pathId: string }
  | { type: 'send' }
  | { type: 'sendAccepted' }
  | { type: 'sendRefused' }
  | { type: 'progress'; status: TrajectoryStatus; mode: TrajectoryMode }
  | { type: 'replan'; mode: TrajectoryMode };

const EDITABLE_PHASES = [
  PlanPhase.Editing,
  PlanPhase.Computing,
  PlanPhase.Choosing,
  PlanPhase.Blocked,
];
const BUSY_PHASES = [PlanPhase.Sending, PlanPhase.Following];
const FINISHED_STATUSES = [
  TrajectoryStatus.Succeeded,
  TrajectoryStatus.Canceled,
  TrajectoryStatus.Idle,
];

export function freshPlan(mode = TrajectoryMode.Waypoints, phase = PlanPhase.Editing): PlanState {
  return { phase, mode, waypoints: [], destination: null, paths: [], chosenId: null };
}

export const INITIAL_PLAN = freshPlan();

export function isEditable(state: PlanState): boolean {
  return EDITABLE_PHASES.includes(state.phase);
}

export function isBusy(state: PlanState): boolean {
  return BUSY_PHASES.includes(state.phase);
}

export function chosenPathOf(state: PlanState): CandidatePath | undefined {
  return state.paths.find((path) => path.id === state.chosenId);
}

export function routeOf(state: PlanState): Waypoint[] | null {
  if (state.mode === TrajectoryMode.Waypoints) {
    return isEditable(state) && state.waypoints.length > 0 ? state.waypoints : null;
  }
  return state.phase === PlanPhase.Choosing ? (chosenPathOf(state)?.waypoints ?? null) : null;
}

function isPristine(state: PlanState): boolean {
  return (
    state.phase === PlanPhase.Editing && state.waypoints.length === 0 && state.destination === null
  );
}

function editablePhase(state: PlanState, mode: TrajectoryMode): PlanPhase {
  return mode === TrajectoryMode.Destination && state.paths.length > 0
    ? PlanPhase.Choosing
    : PlanPhase.Editing;
}

function editing(state: PlanState, changes: Partial<PlanState>): PlanState {
  return { ...state, phase: PlanPhase.Editing, ...changes };
}

function withoutDestination(state: PlanState): PlanState {
  return editing(state, { destination: null, paths: [], chosenId: null });
}

function editWaypoints(state: PlanState, change: (points: Waypoint[]) => Waypoint[]): PlanState {
  if (!isEditable(state) || state.mode !== TrajectoryMode.Waypoints) {
    return state;
  }
  return editing(state, { waypoints: change(state.waypoints) });
}

function progress(state: PlanState, status: TrajectoryStatus, mode: TrajectoryMode): PlanState {
  if (status === TrajectoryStatus.Running) {
    if (state.phase === PlanPhase.Sending) {
      return state;
    }
    return state.phase === PlanPhase.Following ? state : freshPlan(mode, PlanPhase.Following);
  }
  if (status === TrajectoryStatus.Blocked) {
    return state.phase === PlanPhase.Following || isPristine(state)
      ? freshPlan(mode, PlanPhase.Blocked)
      : state;
  }
  if (
    FINISHED_STATUSES.includes(status) &&
    (state.phase === PlanPhase.Following || state.phase === PlanPhase.Blocked)
  ) {
    return freshPlan(state.mode);
  }
  return state;
}

type Handlers = {
  [Type in PlanEvent['type']]: (
    state: PlanState,
    event: Extract<PlanEvent, { type: Type }>,
  ) => PlanState;
};

function setMode(state: PlanState, mode: TrajectoryMode): PlanState {
  if (state.mode === mode) {
    return state;
  }
  return { ...state, mode, phase: isEditable(state) ? editablePhase(state, mode) : state.phase };
}

function clear(state: PlanState): PlanState {
  if (!isEditable(state)) {
    return state;
  }
  return state.mode === TrajectoryMode.Waypoints
    ? editing(state, { waypoints: [] })
    : withoutDestination(state);
}

function pickDestination(state: PlanState, point: Waypoint): PlanState {
  if (!isEditable(state) || state.mode !== TrajectoryMode.Destination) {
    return state;
  }
  return { ...state, phase: PlanPhase.Computing, destination: point, paths: [], chosenId: null };
}

function choosePath(state: PlanState, pathId: string): PlanState {
  return state.phase === PlanPhase.Choosing && state.paths.some((path) => path.id === pathId)
    ? { ...state, chosenId: pathId }
    : state;
}

function refused(state: PlanState): PlanState {
  return state.phase === PlanPhase.Sending
    ? { ...state, phase: editablePhase(state, state.mode) }
    : state;
}

const HANDLERS: Handlers = {
  setMode: (state, event) => setMode(state, event.mode),
  addWaypoint: (state, event) =>
    state.waypoints.length >= MAX_WAYPOINTS
      ? state
      : editWaypoints(state, (points) => [...points, event.point]),
  removeWaypoint: (state, event) =>
    editWaypoints(state, (points) => points.filter((_, position) => position !== event.index)),
  removeLastWaypoint: (state) => editWaypoints(state, (points) => points.slice(0, -1)),
  clear: (state) => clear(state),
  pickDestination: (state, event) => pickDestination(state, event.point),
  pathsFound: (state, event) =>
    state.phase === PlanPhase.Computing
      ? { ...state, phase: PlanPhase.Choosing, destination: event.destination, paths: event.paths }
      : state,
  pathsFailed: (state) => (state.phase === PlanPhase.Computing ? withoutDestination(state) : state),
  choosePath: (state, event) => choosePath(state, event.pathId),
  send: (state) => (routeOf(state) ? { ...state, phase: PlanPhase.Sending } : state),
  sendAccepted: (state) =>
    state.phase === PlanPhase.Sending ? freshPlan(state.mode, PlanPhase.Following) : state,
  sendRefused: (state) => refused(state),
  progress: (state, event) => progress(state, event.status, event.mode),
  replan: (state, event) => (state.phase === PlanPhase.Sending ? state : freshPlan(event.mode)),
};

export function transition(state: PlanState, event: PlanEvent): PlanState {
  const handler = HANDLERS[event.type] as (state: PlanState, event: PlanEvent) => PlanState;
  return handler(state, event);
}
