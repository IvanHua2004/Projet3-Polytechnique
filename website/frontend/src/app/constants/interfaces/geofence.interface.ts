import { Waypoint } from '@app/constants/interfaces/trajectory.interface';

// R.F.19: a rectangle in the map frame, in metres.
export interface Geofence {
  min: Waypoint;
  max: Waypoint;
}

export interface GeofenceUpdate {
  zone: Geofence | null;
}

export interface GeofenceSize {
  width: number;
  height: number;
  area: number;
}

export interface GeofenceResult {
  ok: boolean;
  message: string;
}
