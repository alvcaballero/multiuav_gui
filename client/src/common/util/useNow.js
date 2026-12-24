import { useEffect, useState } from 'react';

// The time, re-rendering every `ms`: for what changes with the clock alone.
export const useNow = (ms = 10000) => {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), ms);
    return () => clearInterval(timer);
  }, [ms]);
  return now;
};
