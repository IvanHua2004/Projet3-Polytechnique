import { HttpClient } from '@angular/common/http';
import { Injectable, inject, signal } from '@angular/core';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class SemanticObjectService {
  private readonly http = inject(HttpClient);
  private readonly objects = signal<SemanticObject[]>([]);

  readonly all = this.objects.asReadonly();

  constructor() {
    this.load();
  }

  load(): void {
    this.http
      .get<{ objects: SemanticObject[] }>(`${environment.apiBaseUrl}${ApiEndpoint.SemanticObjects}`)
      .subscribe({
        next: ({ objects }) => this.objects.set(objects ?? []),
        error: () => undefined,
      });
  }

  set(objects: SemanticObject[]): void {
    this.objects.set(objects);
  }
}
