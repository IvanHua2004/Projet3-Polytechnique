export const environment = {
  apiUrl: 'http://localhost:5050/api',
  // The same server as apiUrl, without the /api prefix: Socket.IO serves its
  // own /socket.io endpoint at the root of the backend.
  socketUrl: 'http://localhost:5050',
};
