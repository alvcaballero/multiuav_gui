const FIRST_DELAY_MS = 2000;
const MAX_DELAY_MS = 30000;

// Wait before the next WebSocket retry: quick after a short radio cut, spaced out while the server stays down.
export const reconnectDelay = (attempt) => Math.min(FIRST_DELAY_MS * 2 ** attempt, MAX_DELAY_MS);
