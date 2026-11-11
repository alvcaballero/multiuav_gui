/** The "Show mission" shortcut a mission-producing call carries. */
export const showMission = async (args, name) => {
  const missionPlanId = args?.missionPlanId || args?.missionPlanid;
  const isValidateMission = name === 'validate_mission' && args?.mission;
  try {
    if (missionPlanId) {
      await fetch(`/api/missions/plans/show/${missionPlanId}`, { method: 'GET' });
    }

    if (isValidateMission) {
      await fetch('/api/missions/showXYZ', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          version: args.mission.version || '3',
          name: args.mission.name || 'Validated Mission',
          route: args.mission.route,
          global_origin: args.mission.global_origin || {
            lat: 41.687222,
            lng: -8.8477450788,
            alt: 0,
          },
        }),
      });
    }
  } catch (error) {
    console.error('Error creating mission:', error);
  }
};
