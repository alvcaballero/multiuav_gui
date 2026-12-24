import { activeMissionsActions, missionActions } from '../../store';
import { map } from '../../map/core/mapInstance';

const flyToMission = (missionData) => {
  const firstWp = (missionData?.route ?? missionData?.tasks)?.[0]?.wp?.[0];
  if (!firstWp || !map) return;
  const [lat, lon] = Array.isArray(firstWp.pos) ? firstWp.pos : [firstWp.pos.lat, firstWp.pos.lon];
  map.easeTo({ center: [lon, lat], zoom: Math.max(map.getZoom(), 14) });
};

/**
 * Puts in the editor a plan the server pushed (`missionPlan`). The caller has checked that nothing is lost.
 * @param {object} missionPlan the message: the plan's data plus its `name` and `planId` (null if not stored)
 * @param {(action: any) => void} dispatch
 * @param {{ fly?: boolean }} [options] `fly` the map to it: only when the operator asked to see it
 */
export const showServerPlan = (missionPlan, dispatch, { fly = false } = {}) => {
  const { planId, ...plan } = missionPlan;
  dispatch(missionActions.updateMission(plan));
  // The server says it only for a plan it has stored.
  if (planId != null) dispatch(missionActions.planSaved({ planId }));
  // It replaced the editor: drop any active selection, and any older plan still waiting to be viewed.
  dispatch(activeMissionsActions.selectMission(null));
  dispatch(missionActions.dismissIncomingPlan());
  if (fly) flyToMission(plan);
};

/**
 * Fetches a MissionPlan by id and loads it into the editor (state.mission) of
 * THIS client only, flying the map to its first waypoint. Unlike
 * GET /api/missions/plans/show/:id, nothing is broadcast to other clients.
 * @param {number} planId
 * @param {(action: any) => void} dispatch
 * @param {string} [name] mission name to show in the editor; defaults to the plan's name
 * @param {() => boolean} [canApply] asked once the plan has arrived: false leaves the editor as it is
 * @returns {Promise<boolean>} whether the plan was loaded
 */
export const loadPlanToEditor = async (planId, dispatch, name, canApply) => {
  try {
    const planRes = await fetch(`/api/missions/plans/${planId}`);
    if (!planRes.ok) return false;
    const plan = await planRes.json();
    const missionData = plan.missionData;
    if (!missionData) return false;
    if (canApply && !canApply()) return false;

    // Plans are either task graphs (tasks[], v4) or the current route format; tag
    // route[] plans '3' so updateMission parses them with RuteConvert, not the legacy parser.
    const version = missionData.tasks ? '4' : '3';
    dispatch(
      missionActions.updateMission({
        ...missionData,
        version,
        name: name ?? plan.name ?? missionData.name ?? `plan ${plan.id}`,
      }),
    );
    dispatch(missionActions.planSaved({ planId: plan.id }));
    flyToMission(missionData);
    return true;
  } catch {
    // fetch failed — silently skip map load
    return false;
  }
};

/**
 * Fetches a manual mission's plan (Mission → MissionPlan) and loads it into the
 * editor via loadPlanToEditor. Shared by MissionTrackingPanel.handleSelect (user
 * clicks a mission) and the initial auto-select of the most recent active
 * mission (SocketController).
 * @param {number} missionId
 * @param {(action: any) => void} dispatch
 * @param {() => boolean} [canApply] see loadPlanToEditor
 * @returns {Promise<boolean>} whether the plan was loaded
 */
export const loadMissionPlanToEditor = async (missionId, dispatch, canApply) => {
  try {
    const res = await fetch(`/api/missions?id=${missionId}`);
    if (!res.ok) return false;
    const record = await res.json();
    const mission = Array.isArray(record) ? record[0] : record;
    const planId = mission?.planId;
    if (!planId) return false;

    return await loadPlanToEditor(planId, dispatch, mission?.name, canApply);
  } catch {
    // fetch failed — silently skip map load
    return false;
  }
};
