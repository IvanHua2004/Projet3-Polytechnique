import { Component, signal } from '@angular/core';
import { RouterOutlet } from '@angular/router';

@Component({
  imports: [RouterOutlet],
  selector: 'app-root',
  styleUrl: './app.scss',
  templateUrl: './app.html',
})
export class App {
  protected readonly title = signal('frontend');
  protected readonly backend = signal('');

  protected async getBackend() {
    const response = await fetch('http://localhost:5050/');
    const val = await response.text();
    this.backend.set(val);
  }

}
