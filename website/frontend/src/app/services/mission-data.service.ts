import { Injectable, signal } from '@angular/core';

export type MissionStatus = 'inProgress' | 'pending' | 'planned' | 'priority';

export interface Mission {
  id: string;
  name: string;
  robots: string[];
  status: MissionStatus;
  progress: number | null;
}

export const MISSION_STATUS_LABEL: Record<MissionStatus, string> = {
  inProgress: 'En cours',
  pending: 'En attente',
  planned: 'Planifiée',
  priority: 'Prioritaire',
};

const MISSION_ID_LENGTH = 4;

const INITIAL_MISSIONS: Mission[] = [
  { id: '0001', name: 'Patrol Zone A - Secteur Nord', robots: ['Alpha-01'], status: 'inProgress', progress: 72 },
  { id: '0002', name: 'Transport colis B3 → Dock 7', robots: ['Beta-02'], status: 'inProgress', progress: 45 },
  { id: '0003', name: 'Inspection capteurs Zone C', robots: [], status: 'pending', progress: null },
  { id: '0004', name: 'Recharge automatique Bay 2', robots: ['Gamma-03'], status: 'planned', progress: null },
  { id: '0005', name: 'Scan thermique Bâtiment A', robots: [], status: 'pending', progress: null },
  { id: '0006', name: 'Livraison urgente Dock 12', robots: [], status: 'priority', progress: null },
];

@Injectable({ providedIn: 'root' })
export class MissionDataService {
  private readonly missions = signal<Mission[]>(INITIAL_MISSIONS);

  readonly all = this.missions.asReadonly();

  addMission(robotNames: string[]): Mission {
    const id = String(this.missions().length + 1).padStart(MISSION_ID_LENGTH, '0');
    const mission: Mission = {
      id,
      name: `Mission commune - ${robotNames.join(' + ')}`,
      robots: robotNames,
      status: 'inProgress',
      progress: 0,
    };
    this.missions.update((current) => [...current, mission]);
    return mission;
  }
}
