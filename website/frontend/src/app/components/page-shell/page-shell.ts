import { Component, input } from '@angular/core';
import { RouterLink } from '@angular/router';

@Component({
  selector: 'app-page-shell',
  imports: [RouterLink],
  templateUrl: './page-shell.html',
  styleUrl: './page-shell.scss',
})
export class PageShell {
  readonly title = input.required<string>();
  readonly backRoute = input<string>('/');
}
