import { Injectable } from '@angular/core';

export type RobotStatus = 'online' | 'mission' | 'maintenance' | 'offline';

export interface MapMarker {
  x: number;
  y: number;
  label: string;
}

export interface RobotStat {
  id: string;
  name: string;
  status: RobotStatus;
  battery: number;
  zone: string;
  mission: string | null;
  timeRemainingMin: number | null;
  position: MapMarker;
  obstacles: MapMarker[];
}

export const ROBOT_STATUS_LABEL: Record<RobotStatus, string> = {
  online: 'En ligne',
  mission: 'En mission',
  maintenance: 'Maintenance',
  offline: 'Hors ligne',
};

const ROBOTS: RobotStat[] = [
  {
    id: 'alpha-01',
    name: 'Alpha-01',
    status: 'online',
    battery: 87,
    zone: 'Zone A',
    mission: 'Patrol',
    timeRemainingMin: 10,
    position: { x: 62, y: 78, label: 'Alpha-01' },
    obstacles: [{ x: 27, y: 50, label: 'Obstacle' }],
  },
  {
    id: 'beta-02',
    name: 'Beta-02',
    status: 'mission',
    battery: 62,
    zone: 'Zone B',
    mission: 'Transport 03',
    timeRemainingMin: 22,
    position: { x: 45, y: 42, label: 'Beta-02' },
    obstacles: [],
  },
  {
    id: 'gamma-03',
    name: 'Gamma-03',
    status: 'maintenance',
    battery: 15,
    zone: 'Atelier',
    mission: null,
    timeRemainingMin: null,
    position: { x: 50, y: 50, label: 'Gamma-03' },
    obstacles: [],
  },
  {
    id: 'delta-04',
    name: 'Delta-04',
    status: 'offline',
    battery: 0,
    zone: 'Zone D',
    mission: null,
    timeRemainingMin: null,
    position: { x: 50, y: 50, label: 'Delta-04' },
    obstacles: [],
  },
];

@Injectable({ providedIn: 'root' })
export class RobotDataService {
  getAll(): RobotStat[] {
    return ROBOTS;
  }

  getById(id: string): RobotStat | undefined {
    return ROBOTS.find((robot) => robot.id === id);
  }
}
