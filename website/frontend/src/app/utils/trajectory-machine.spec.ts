import {
  CandidatePath,
  TrajectoryMode,
  TrajectoryStatus,
} from '@app/constants/interfaces/trajectory.interface';
import {
  INITIAL_PLAN,
  PlanEvent,
  PlanPhase,
  PlanState,
  freshPlan,
  routeOf,
  transition,
} from './trajectory-machine';

const PATHS: CandidatePath[] = [
  { id: 'path-1', length: 4, waypoints: [{ x: 4, y: 0 }] },
  { id: 'path-2', length: 6, waypoints: [{ x: 2, y: 2 }] },
];

function run(state: PlanState, ...events: PlanEvent[]): PlanState {
  return events.reduce(transition, state);
}

function choosing(): PlanState {
  return run(
    freshPlan(TrajectoryMode.Destination),
    { type: 'pickDestination', point: { x: 4, y: 0 } },
    { type: 'pathsFound', destination: { x: 4, y: 0 }, paths: PATHS },
  );
}

describe('trajectory machine', () => {
  it('should only take waypoints in the waypoints mode', () => {
    const state = run(INITIAL_PLAN, { type: 'addWaypoint', point: { x: 1, y: 2 } });
    expect(routeOf(state)).toEqual([{ x: 1, y: 2 }]);

    const destination = freshPlan(TrajectoryMode.Destination);
    expect(transition(destination, { type: 'addWaypoint', point: { x: 1, y: 2 } })).toBe(
      destination,
    );
  });

  it('should go from computing to choosing, and only be ready once a path is chosen', () => {
    const state = choosing();
    expect(state.phase).toBe(PlanPhase.Choosing);
    expect(routeOf(state)).toBeNull();

    expect(routeOf(transition(state, { type: 'choosePath', pathId: 'path-2' }))).toEqual(
      PATHS[1].waypoints,
    );
  });

  it('should drop the destination when no path is found', () => {
    const state = run(
      freshPlan(TrajectoryMode.Destination),
      { type: 'pickDestination', point: { x: 4, y: 0 } },
      { type: 'pathsFailed' },
    );
    expect(state).toEqual(freshPlan(TrajectoryMode.Destination));
  });

  it('should keep the draft and the candidates while switching modes', () => {
    const state = run(
      choosing(),
      { type: 'choosePath', pathId: 'path-1' },
      { type: 'setMode', mode: TrajectoryMode.Waypoints },
      { type: 'addWaypoint', point: { x: 1, y: 1 } },
      { type: 'setMode', mode: TrajectoryMode.Destination },
    );
    expect(state.phase).toBe(PlanPhase.Choosing);
    expect(state.chosenId).toBe('path-1');
    expect(state.waypoints).toEqual([{ x: 1, y: 1 }]);
  });

  it('should follow once the robot accepts, and go back to editing when it refuses', () => {
    const draft = run(INITIAL_PLAN, { type: 'addWaypoint', point: { x: 1, y: 2 } });
    const sending = transition(draft, { type: 'send' });
    expect(sending.phase).toBe(PlanPhase.Sending);

    expect(transition(sending, { type: 'sendAccepted' })).toEqual(
      freshPlan(TrajectoryMode.Waypoints, PlanPhase.Following),
    );
    expect(transition(sending, { type: 'sendRefused' })).toEqual(draft);
  });

  it('should only let the tab change while following', () => {
    const following = freshPlan(TrajectoryMode.Destination, PlanPhase.Following);
    expect(transition(following, { type: 'setMode', mode: TrajectoryMode.Waypoints })).toEqual({
      ...following,
      mode: TrajectoryMode.Waypoints,
    });

    const events: PlanEvent[] = [
      { type: 'pickDestination', point: { x: 1, y: 1 } },
      { type: 'addWaypoint', point: { x: 1, y: 1 } },
      { type: 'clear' },
      { type: 'send' },
    ];
    events.forEach((event) => expect(transition(following, event)).toBe(following));
  });

  it('should track the trajectory the robot reports', () => {
    const following = transition(INITIAL_PLAN, {
      type: 'progress',
      status: TrajectoryStatus.Running,
      mode: TrajectoryMode.Destination,
    });
    expect(following).toEqual(freshPlan(TrajectoryMode.Destination, PlanPhase.Following));

    const blocked = transition(following, {
      type: 'progress',
      status: TrajectoryStatus.Blocked,
      mode: TrajectoryMode.Destination,
    });
    expect(blocked.phase).toBe(PlanPhase.Blocked);

    const done = transition(blocked, {
      type: 'progress',
      status: TrajectoryStatus.Canceled,
      mode: TrajectoryMode.Destination,
    });
    expect(done).toEqual(freshPlan(TrajectoryMode.Destination));
  });

  it('should wait for the answer to its request before following', () => {
    const sending = run(
      INITIAL_PLAN,
      { type: 'addWaypoint', point: { x: 1, y: 2 } },
      { type: 'send' },
      { type: 'progress', status: TrajectoryStatus.Running, mode: TrajectoryMode.Waypoints },
    );
    expect(sending.phase).toBe(PlanPhase.Sending);
  });

  it('should let a blocked robot be planned again', () => {
    const blocked = freshPlan(TrajectoryMode.Waypoints, PlanPhase.Blocked);
    const state = transition(blocked, { type: 'addWaypoint', point: { x: 1, y: 2 } });
    expect(state.phase).toBe(PlanPhase.Editing);
    expect(routeOf(state)).toEqual([{ x: 1, y: 2 }]);
  });
});
