import { Component } from '@angular/core';
import { RouterLink, RouterLinkActive } from '@angular/router';

interface NavTab {
  label: string;
  route: string;
}

@Component({
  selector: 'app-dashboard-header',
  imports: [RouterLink, RouterLinkActive],
  templateUrl: './dashboard-header.html',
  styleUrl: './dashboard-header.scss',
})
export class DashboardHeader {
  protected readonly tabs: NavTab[] = [
    { label: 'Robot Stats', route: '/robot-stats' },
    { label: 'Missions', route: '/missions' },
    { label: 'Cartes', route: '/cartes' },
  ];
}
