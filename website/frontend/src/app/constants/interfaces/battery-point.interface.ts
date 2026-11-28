export interface BatteryPoint {
  // Metres the robots of the mission had covered together.
  distance: number;
  // Their mean battery at that point, in percent.
  battery: number;
}
