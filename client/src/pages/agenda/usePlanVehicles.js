import { useEffect, useRef, useState } from 'react';

import { planVehicles } from '../../common/util/scheduleRules';

// The vehicles of each stored plan of the agenda (`{ planId: names }`): a schedule row does not carry them. A plan is
// never edited, so each one is read once.
export function usePlanVehicles(planIds) {
  const [vehicles, setVehicles] = useState({});
  const askedRef = useRef(new Set());
  const key = planIds.join(',');

  useEffect(() => {
    key
      .split(',')
      .filter((id) => id && !askedRef.current.has(id))
      .forEach(async (id) => {
        askedRef.current.add(id);
        try {
          const response = await fetch(`/api/missions/plans/${id}`);
          if (!response.ok) throw new Error(response.statusText);
          const names = planVehicles((await response.json()).missionData);
          setVehicles((current) => ({ ...current, [id]: names }));
        } catch {
          askedRef.current.delete(id); // asked again when the list changes
        }
      });
  }, [key]);

  return vehicles;
}
