import { Component } from '@angular/core';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';
import { PageShell } from '../../components/page-shell/page-shell';

type MissionStatus = 'in-progress' | 'pending' | 'planned' | 'priority';

interface Mission {
  id: string;
  name: string;
  robot: string;
  status: MissionStatus;
  progress: number | null;
}

const STATUS_LABEL: Record<MissionStatus, string> = {
  'in-progress': 'En cours',
  pending: 'En attente',
  planned: 'Planifiée',
  priority: 'Prioritaire',
};

@Component({
  selector: 'app-mission-page',
  imports: [DashboardHeader, PageShell],
  templateUrl: './mission-page.html',
  styleUrl: './mission-page.scss',
})
export class MissionPage {
  protected readonly statusLabel = STATUS_LABEL;

  protected readonly missions: Mission[] = [
    { id: '0001', name: 'Patrol Zone A - Secteur Nord', robot: 'Alpha-01', status: 'in-progress', progress: 72 },
    { id: '0002', name: 'Transport colis B3 → Dock 7', robot: 'Beta-02', status: 'in-progress', progress: 45 },
    { id: '0003', name: 'Inspection capteurs Zone C', robot: '-', status: 'pending', progress: null },
    { id: '0004', name: 'Recharge automatique Bay 2', robot: 'Gamma-03', status: 'planned', progress: null },
    { id: '0005', name: 'Scan thermique Bâtiment A', robot: '-', status: 'pending', progress: null },
    { id: '0006', name: 'Livraison urgente Dock 12', robot: '-', status: 'priority', progress: null },
  ];
}
