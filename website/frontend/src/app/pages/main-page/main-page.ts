import { Component } from '@angular/core';
import { RouterLink } from '@angular/router';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';

type TabIcon = 'robot' | 'target' | 'map';

interface DashboardTab {
  label: string;
  icon: TabIcon;
  description: string;
  route: string;
}

@Component({
  selector: 'app-main-page',
  imports: [RouterLink, DashboardHeader],
  templateUrl: './main-page.html',
  styleUrl: './main-page.scss',
})
export class MainPage {
  protected readonly tabs: DashboardTab[] = [
    {
      label: 'Robot Stats',
      icon: 'robot',
      description: "Suivez l'état et les performances de vos robots en temps réel",
      route: '/robot-stats',
    },
    {
      label: 'Missions',
      icon: 'target',
      description: 'Gérez et assignez les missions à votre flotte robotique',
      route: '/missions',
    },
    {
      label: 'Cartes',
      icon: 'map',
      description: 'Visualisez la position de vos robots sur la carte interactive',
      route: '/cartes',
    },
  ];
}
