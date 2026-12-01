// What DELETE /api/missions answers: how many missions that were over it deleted.
export interface MissionsDeletion {
  deleted: number;
  message: string;
}
