import { Injectable } from '@angular/core';
import { io, Socket } from 'socket.io-client';
import { environment } from '../../environments/environment';

@Injectable({
  providedIn: 'root',
})
export class SocketService {
  socket!: Socket;

  isSocketAlive(): boolean {
    return this.socket && this.socket.connected;
  }

  connect(): void {
    this.socket = io(environment.socketUrl, { transports: ['websocket'], upgrade: false });
  }

  disconnect(): void {
    if (this.socket) {
      this.socket.disconnect();
    }
  }

  on<T>(event: string, action: (data: T) => void): void {
    this.socket.on(event, action);
  }

  send<T>(event: string, data?: T, callback?: (error: Error | null) => void): void {
    if (this.socket.connected) {
      const args = [];
      if (data !== undefined) args.push(data);
      if (callback !== undefined) args.push(callback);
      this.socket.emit(event, ...args);
    }
  }

  configureBaseSocketFeatures(): void {
    if (!this.isSocketAlive()) {
      this.connect();
    }
  }

  waitUntilConnected(): Promise<void> {
    if (this.isSocketAlive()) {
      return Promise.resolve();
    }
    return new Promise((resolve) => {
      this.on('connect', () => resolve());
    });
  }

  off(event: string): void {
    if (this.socket) {
      this.socket.off(event);
    }
  }
}
