import { Component } from '@angular/core';
import { RouterLink } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { NAV_TABS } from '@app/constants/const/navigation.const';
import { TabIcon } from '@app/constants/types/tab-icon.type';

@Component({
  selector: 'app-main-page',
  imports: [RouterLink, DashboardHeader],
  templateUrl: './main-page.html',
  styleUrl: './main-page.scss',
})
export class MainPage {
  protected readonly tabs = NAV_TABS;
  protected readonly tabIcon = TabIcon;
}
