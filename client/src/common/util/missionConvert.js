// Lista de atributos posibles
const ROUTE_CONVERT_ATTRS = [
  'mode_landing',
  'mode_yaw',
  'mode_gimbal',
  'mode_trace',
  'mode_goto_first',
  'mode_speed',
  'idle_vel',
  'max_vel',
];

export const RuteConvert = (data) => {
  if (Array.isArray(data.tasks)) {
    return withTaskIds(RuteConvertv3(tasksToEditorRoutes(data.tasks)));
  }
  if (data.version == '3') {
    return withTaskIds(RuteConvertv3(data.route));
  }
  return withTaskIds(RuteConvertlegacy(data));
};

// First free `T<n>`. A task id is assigned once and kept: deriving it from the route's
// position would rename a task (and break every depends_on pointing at it) whenever
// an earlier route is deleted.
export const nextTaskId = (routes) => {
  const used = new Set(routes.map((r) => r.task_id));
  let n = 1;
  while (used.has(`T${n}`)) n += 1;
  return `T${n}`;
};

// Routes from legacy plans/files have no task_id: give each a stable one so it can be
// referenced in depends_on. In order, so a legacy route[] gets the same T1..Tn the
// server's route[] adapter would assign.
const withTaskIds = (routes) => {
  const assigned = routes.map((r) => ({ ...r }));
  for (const r of assigned) {
    if (!r.task_id) r.task_id = nextTaskId(assigned);
  }
  return assigned;
};

// The editor edits a task-graph plan (v4) as routes. Each route keeps its task's
// task_id/depends_on/action/wait_for (and accepts legacy min_battery, normalized into
// wait_for.battery) so sending it back (routesToTasks) keeps dependencies and opt-in
// battery waits, plus its altitude_ref (server taskGraph.js ALTITUDE_REF): absent means
// the height over the takeoff point, so dropping an `amsl` would fly too high.
const TASK_META = ['task_id', 'depends_on', 'action', 'altitude_ref', 'wait_for', 'min_battery'];

const tasksToEditorRoutes = (tasks) =>
  tasks.map(({ device, params, ...rest }) => ({ ...rest, uav: device, attributes: params ?? {} }));

// Editor routes → task-graph wire format (server taskGraph.js).
export const routesToTasks = (routes) =>
  withTaskIds(routes).map((route) => {
    const { uav, attributes, task_id, depends_on, action, wait_for, min_battery, ...rest } = route;
    delete rest.id; // the editor's list index, not part of the wire format
    const waitBattery =
      typeof wait_for?.battery === 'number'
        ? wait_for.battery
        : typeof min_battery === 'number'
          ? min_battery
          : null;
    return {
      ...rest,
      task_id,
      device: uav,
      action: action || 'ROUTE',
      depends_on: depends_on ?? [],
      ...(waitBattery != null
        ? {
            wait_for: {
              battery: waitBattery,
              ...(wait_for?.auto_takeoff ? { auto_takeoff: true } : {}),
            },
          }
        : {}),
      params: attributes ?? {},
    };
  });

// The stored plan (MissionPlan id) the editor shows, or null once it was edited or if it never was one. `savedPlan`
// keeps the very `route` the plan was loaded with: Redux (immer) gives a new one on any change, so the same reference
// means nobody touched it. An edit undone by hand counts as an edit: it only costs storing one more plan.
export const savedPlanIdOf = ({ savedPlan, route }) =>
  savedPlan && savedPlan.route === route ? savedPlan.id : null;

export const RuteConvertv3 = (route) => {
  const rt = [];
  let latlongError = false;

  for (let uavN = 0; uavN < route.length; uavN++) {
    const src = route[uavN];
    const dst = {
      id: uavN,
      name: src.name,
      wp: [],
      attributes: {},
    };
    if ('uav' in src) dst.uav = src.uav;
    TASK_META.forEach((key) => {
      if (key in src) dst[key] = src[key];
    });
    // Normalize legacy `min_battery` into `wait_for: { battery }` so the editor has a single representation.
    if (typeof dst.wait_for?.battery !== 'number' && typeof dst.min_battery === 'number') {
      dst.wait_for = { battery: dst.min_battery };
    }
    delete dst.min_battery;

    // Waypoints
    if (Array.isArray(src.wp)) {
      for (let wpN = 0; wpN < src.wp.length; wpN++) {
        const wpSrc = src.wp[wpN];
        const wpDst = {
          pos: wpSrc.pos,
          yaw: wpSrc.yaw,
          gimbal: wpSrc.gimbal,
        };
        // Validación de lat/lon
        if (Math.abs(Number(wpSrc.pos[0])) > 90 || Math.abs(Number(wpSrc.pos[1])) > 90) {
          console.log(
            `Error en latitud o longitud en UAV ${uavN + 1} WP ${wpN + 1} pos ${wpSrc.pos}`,
          );
          latlongError = true;
        }
        if (wpSrc.speed != null) wpDst.speed = wpSrc.speed;
        if (wpSrc.mode_turn != null) wpDst.mode_turn = wpSrc.mode_turn;
        // transit | inspection | takeoff | landing (set by planner or editor): transit legs draw dashed
        if (wpSrc.type != null && wpSrc.type !== '') wpDst.type = wpSrc.type;
        if (wpSrc.notes != null && wpSrc.notes !== '') wpDst.notes = wpSrc.notes;
        if ('action' in wpSrc) wpDst.action = wpSrc.action;
        // What it inspects (coverage and relief are counted by it) and the planner's own label: kept as they come.
        if (wpSrc.target_id != null) wpDst.target_id = wpSrc.target_id;
        if (wpSrc.tag != null) wpDst.tag = wpSrc.tag;
        dst.wp.push(wpDst);
      }
    }

    // Atributos
    const attrSrc = src.attributes || src;
    ROUTE_CONVERT_ATTRS.forEach((key) => {
      if (key in attrSrc) {
        dst.attributes[key] = attrSrc[key];
        if (key === 'mode_landing' && src.attributes) {
          console.log('have modelanding' + uavN);
        }
      }
    });

    rt.push(dst);
  }

  if (latlongError) {
    console.error('Error en coordenadas latitud y longitud valores entre -90 y 90');
    return [];
  }
  return rt;
};

const LEGACY_CONVERT_ATTRS = ['mode_landing', 'mode_yaw', 'idle_vel', 'max_vel'];

const RuteConvertlegacy = (mission) => {
  const rt = [];

  for (let uavN = 1; uavN <= mission['uav_n']; uavN++) {
    const uavKey = 'uav_' + uavN;
    if (!mission.hasOwnProperty(uavKey)) continue;

    const uavNx = uavN - 1;
    const uavData = mission[uavKey];
    const wpCount = uavData['wp_n'] || 0;

    const uavObj = {
      id: uavNx,
      uav: uavKey,
      name: uavKey,
      wp: [],
      attributes: {},
    };

    // Waypoints
    for (let wpN = 0; wpN < wpCount; wpN++) {
      const wp = uavData['wp_' + wpN];
      if (!wp) continue;
      const pos = wp.length === 3 ? wp : wp.slice(0, -1);
      const yaw = wp.length === 3 ? 0 : wp[3];
      uavObj.wp.push({ pos, yaw });
    }

    // Global attributes
    LEGACY_CONVERT_ATTRS.forEach((attr) => {
      if (mission.hasOwnProperty(attr) && attr !== 'max_vel') {
        uavObj.attributes[attr] = mission[attr];
      }
    });

    // UAV-specific attributes
    const attrSrc = uavData.attributes || uavData;
    LEGACY_CONVERT_ATTRS.forEach((attr) => {
      if (attr in attrSrc) {
        uavObj.attributes[attr] = attrSrc[attr];
        if (attr === 'mode_landing' && uavData.attributes) {
          console.log('have modelanding' + uavN);
        }
      }
    });

    rt[uavNx] = uavObj;
  }

  console.log('-----------   legacy   --------');
  console.log(rt);
  return rt;
};
