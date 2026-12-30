import { useEffect, useState } from 'react';

// Whole seconds until `deadline` (ISO date), refreshed while there is one; null without it.
export const useSecondsLeft = (deadline) => {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    if (!deadline) return undefined;
    setNow(Date.now());
    const timer = setInterval(() => setNow(Date.now()), 250);
    return () => clearInterval(timer);
  }, [deadline]);
  return deadline ? Math.max(0, Math.ceil((Date.parse(deadline) - now) / 1000)) : null;
};
