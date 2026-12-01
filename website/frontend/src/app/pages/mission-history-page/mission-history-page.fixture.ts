import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';

export const MISSIONS = [
  {
    id: 2,
    startedAt: '2026-10-30T18:02:11+00:00',
    kind: MissionKind.Exploration,
    eventCount: 2,
    distance: 19.85,
    duration: 125,
    robots: ['go2_1', 'go2_2'],
    status: MissionStatus.Finished,
  },
  {
    id: 1,
    startedAt: '2026-10-29T09:00:00+00:00',
    kind: MissionKind.Exploration,
    eventCount: 1,
    distance: null,
    duration: null,
    robots: ['go2_1'],
    status: MissionStatus.Interrupted,
  },
];

export const MAP = {
  image: 'data:image/png;base64,iVBORw0KGgo=',
  width: 2,
  height: 1,
  resolution: 0.05,
  origin: { x: -6.1, y: -5.1 },
};
