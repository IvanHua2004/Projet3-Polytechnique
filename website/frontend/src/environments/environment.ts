export const environment = {
  // Relative to the page's origin, so the dashboard works from any computer on
  // the network: nginx (or the dev server's proxy) forwards these to the backend.
  apiUrl: '/api',
  // Socket.IO serves its own /socket.io endpoint at the root of the backend.
  socketUrl: '/',
};
