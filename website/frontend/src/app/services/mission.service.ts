import { HttpClient } from '@angular/common/http';
import { Injectable } from '@angular/core';
import { environment } from '../../environments/environment';

@Injectable({
  providedIn: 'root',
})
export class MissionService {
  private readonly baseUrl = `${environment.apiUrl}/missions`;

  constructor(private readonly http: HttpClient) {}

  // R.F.2 — Lancer la mission d'un robot depuis l'interface
  start(robotId: string) {
    return this.http.post(`${this.baseUrl}/start`, { robotId });
  }

  // R.F.2 — Terminer la mission d'un robot depuis l'interface
  end(robotId: string) {
    return this.http.post(`${this.baseUrl}/end`, { robotId });
  }

  // R.F.6 — Retour à la base : renvoie le robot à son point de départ
  returnToBase(robotId: string) {
    return this.http.post(`${this.baseUrl}/return-to-base`, { robotId });
  }
}
