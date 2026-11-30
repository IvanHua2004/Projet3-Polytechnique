import { Injectable, signal } from '@angular/core';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';

// The list comes from the socket, on connect and after every change, as the obstacles' does.
@Injectable({ providedIn: 'root' })
export class SemanticObjectService {
  private readonly objects = signal<SemanticObject[]>([]);

  readonly all = this.objects.asReadonly();

  set(objects: SemanticObject[]): void {
    this.objects.set(objects);
  }
}
