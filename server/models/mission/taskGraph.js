import { ON_FAILURE } from '../../config/status.js';

export const TASK_GRAPH_VERSION = '4';
export const LEGACY_ROUTE_ACTION = 'ROUTE';

// What wp.pos[2] of a geodetic task means. Per task (not per mission) so it survives the bare
// route[] the MCP loads. Absent = RELATIVE, the height over the takeoff point: what the mission
// editor writes and what convertMissionXYZToLatLong gives (its origin has alt 0). Nothing in the
// GCS produces AMSL today; a producer that does must say so.
export const ALTITUDE_REF = Object.freeze({
  RELATIVE: 'relative',
  AMSL: 'amsl',
});

/**
 * Opt-in battery wait threshold (%) of a task: `wait_for.battery` (current v4 format) or legacy `min_battery`
 * (kept so stored v4 plans still work). Null when the task does not opt in to waiting for a battery change.
 */
export function waitForBatteryOf(task) {
  const value = task?.wait_for?.battery ?? task?.min_battery;
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

/** `wait_for.auto_takeoff`: once the battery wait is over, take off after a countdown instead of waiting for a click. */
export function autoTakeoffOf(task) {
  return task?.wait_for?.auto_takeoff === true;
}

export class TaskGraphError extends Error {
  constructor(errors) {
    super(`Invalid task graph: ${errors.join('; ')}`);
    this.name = 'TaskGraphError';
    this.errors = errors;
    this.status = 400;
  }
}

// task_id comes from the array index, not route.id: planners (LLM) have been seen
// emitting duplicate or missing route ids, and the index is unique by construction.
export function routeToTask(route, index) {
  const { uav, attributes, wp, id: _legacyId, ...rest } = route;
  return {
    ...rest,
    task_id: `T${index + 1}`,
    device: uav,
    action: LEGACY_ROUTE_ACTION,
    depends_on: [],
    params: attributes ?? {},
    wp: wp ?? [],
  };
}

/**
 * The element a waypoint inspects or overflies (`wp.target_id`), as the one type it is kept in: a non-empty string
 * (planners use catalog ids, which are numbers, and names). Null when there is none, undefined when it is not one.
 */
export function targetIdOf(value) {
  if (value == null) return null;
  if (typeof value === 'number') return Number.isFinite(value) ? String(value) : undefined;
  if (typeof value !== 'string') return undefined;
  return value.trim() || undefined;
}

const withTargetId = (wp) => {
  if (wp?.target_id === undefined) return wp;
  const { target_id, ...rest } = wp;
  const id = targetIdOf(target_id);
  if (id === null) return rest;
  return { ...rest, target_id: id ?? target_id };
};

const withTargetIdsOf = (item) => (Array.isArray(item?.wp) ? { ...item, wp: item.wp.map(withTargetId) } : item);

/** A mission (tasks[] or route[], shape kept) with every valid `wp.target_id` as a string and no null ones. */
export function withTargetIds(missionData) {
  const out = { ...missionData };
  if (Array.isArray(out.tasks)) out.tasks = out.tasks.map(withTargetIdsOf);
  if (Array.isArray(out.route)) out.route = out.route.map(withTargetIdsOf);
  return out;
}

export function normalizeMission(missionData) {
  if (missionData == null || typeof missionData !== 'object') {
    throw new TaskGraphError(['mission must be an object']);
  }
  const { route, tasks, version: _version, ...rest } = missionData;
  const hasTasks = Array.isArray(tasks);
  const hasRoutes = Array.isArray(route);

  if (hasTasks && hasRoutes) {
    throw new TaskGraphError(['mission has both tasks[] and route[]; send only one']);
  }
  if (!hasTasks && !hasRoutes) {
    throw new TaskGraphError(['mission must have tasks[] or route[]']);
  }

  const normalizedTasks = hasTasks
    ? tasks.map((t) => ({ ...t, depends_on: t?.depends_on ?? [] }))
    : route.map(routeToTask);

  const errors = [...onFailureErrors(rest, 'mission'), ...validateTaskGraph(normalizedTasks)];
  if (errors.length > 0) throw new TaskGraphError(errors);

  return { ...rest, version: TASK_GRAPH_VERSION, tasks: normalizedTasks.map(withTargetIdsOf) };
}

/**
 * The one-task mission a single device gets loaded with. depends_on is dropped:
 * the tasks it points to are not part of this payload, and ordering is the
 * dispatcher's job, not the device's.
 * @param {object} mission - a normalized mission (see normalizeMission)
 */
export function missionForTask(mission, taskId) {
  const task = mission.tasks.find((t) => t.task_id === taskId);
  if (!task) return null;
  return { ...mission, tasks: [{ ...task, depends_on: [] }] };
}

const onFailureErrors = (item, label) =>
  item?.on_failure == null || Object.values(ON_FAILURE).includes(item.on_failure)
    ? []
    : [`${label}: on_failure must be one of ${Object.values(ON_FAILURE).join(', ')}`];

/**
 * Returns a list of human-readable errors (empty when valid). Graph-level checks
 * (cycles, same-device ordering) only run once every task is structurally sound.
 */
export function validateTaskGraph(tasks) {
  if (!Array.isArray(tasks) || tasks.length === 0) {
    return ['tasks must be a non-empty array'];
  }

  const errors = [];
  const ids = new Set();
  for (const [i, task] of tasks.entries()) {
    const label = typeof task?.task_id === 'string' && task.task_id ? task.task_id : `tasks[${i}]`;
    if (typeof task?.task_id !== 'string' || task.task_id.trim() === '') {
      errors.push(`${label}: task_id must be a non-empty string`);
    } else if (ids.has(task.task_id)) {
      errors.push(`${label}: duplicate task_id`);
    } else {
      ids.add(task.task_id);
    }
    if (typeof task?.device !== 'string' || task.device.trim() === '') {
      errors.push(`${label}: device must be a non-empty string`);
    }
    if (!Array.isArray(task?.wp) || task.wp.length === 0) {
      errors.push(`${label}: wp must be a non-empty array`);
    } else {
      for (const [w, wp] of task.wp.entries()) {
        if (targetIdOf(wp?.target_id) === undefined) {
          errors.push(`${label}: wp ${w + 1}: target_id must be a non-empty string or a number`);
        }
      }
    }
    errors.push(...onFailureErrors(task, label));
    if (!Array.isArray(task?.depends_on)) {
      errors.push(`${label}: depends_on must be an array`);
    }
    // Without this, a planner still speaking the route vocabulary would silently
    // lose its flight params (max_vel, mode_yaw...) and fly on defaults.
    if (task?.attributes !== undefined && task?.params === undefined) {
      errors.push(`${label}: uses 'attributes'; tasks use 'params'`);
    }
    // A typo ('AMSL') must not fall back to relative: the vehicle would fly hundreds of meters off.
    if (task?.altitude_ref !== undefined && !Object.values(ALTITUDE_REF).includes(task.altitude_ref)) {
      errors.push(`${label}: altitude_ref must be one of ${Object.values(ALTITUDE_REF).join(', ')}`);
    }
    // Opt-in wait for a battery change/recharge between flights (`wait_for: { battery: 80 }`; legacy `min_battery`
    // is still accepted for stored v4 plans). Separated from the safety gate (`missionValidator.batteryProblems`),
    // which always estimates route consumption and fails by default instead of waiting silently.
    if (task?.wait_for !== undefined && task.wait_for !== null) {
      if (typeof task.wait_for !== 'object' || Array.isArray(task.wait_for)) {
        errors.push(`${label}: wait_for must be an object`);
      } else {
        for (const key of Object.keys(task.wait_for)) {
          if (key !== 'battery' && key !== 'auto_takeoff') {
            errors.push(`${label}: wait_for has unknown condition '${key}'`);
          }
        }
        const auto = task.wait_for.auto_takeoff;
        if (auto !== undefined && typeof auto !== 'boolean') {
          errors.push(`${label}: wait_for.auto_takeoff must be true or false`);
        } else if (auto === true && waitForBatteryOf(task) === null) {
          errors.push(`${label}: wait_for.auto_takeoff needs a battery level to wait for`);
        }
        const bat = task.wait_for.battery;
        if (
          bat !== undefined &&
          bat !== null &&
          !(typeof bat === 'number' && Number.isFinite(bat) && bat >= 0 && bat <= 100)
        ) {
          errors.push(`${label}: wait_for.battery must be a percentage between 0 and 100`);
        }
      }
    }
    if (
      task?.min_battery !== undefined &&
      task.min_battery !== null &&
      !(typeof task.min_battery === 'number' && Number.isFinite(task.min_battery) && task.min_battery >= 0 && task.min_battery <= 100)
    ) {
      errors.push(`${label}: min_battery must be a percentage between 0 and 100`);
    }
    if (
      typeof task?.wait_for?.battery === 'number' &&
      typeof task?.min_battery === 'number' &&
      task.wait_for.battery !== task.min_battery
    ) {
      errors.push(`${label}: wait_for.battery and min_battery cannot have different values`);
    }
  }
  if (errors.length > 0) return errors;

  for (const task of tasks) {
    for (const dep of task.depends_on) {
      if (dep === task.task_id) errors.push(`${task.task_id}: depends on itself`);
      else if (!ids.has(dep)) errors.push(`${task.task_id}: depends on unknown task '${dep}'`);
    }
  }
  if (errors.length > 0) return errors;

  const order = topologicalOrder(tasks);
  if (order.length < tasks.length) {
    const sorted = new Set(order);
    const inCycle = tasks.filter((t) => !sorted.has(t.task_id)).map((t) => t.task_id);
    return [`dependency cycle among tasks: ${inCycle.join(', ')}`];
  }

  // A device runs one task at a time, so its tasks must form a chain in the graph;
  // two unordered tasks on the same device would be dispatched concurrently.
  const ancestors = ancestorsMap(tasks, order);
  const byDevice = groupByDevice(tasks);
  for (const [device, deviceTasks] of byDevice) {
    for (let i = 0; i < deviceTasks.length; i++) {
      for (let j = i + 1; j < deviceTasks.length; j++) {
        const a = deviceTasks[i].task_id;
        const b = deviceTasks[j].task_id;
        if (!ancestors.get(a).has(b) && !ancestors.get(b).has(a)) {
          errors.push(`device '${device}': tasks ${a} and ${b} are not ordered by depends_on`);
        }
      }
    }
  }
  return errors;
}

// Kahn's algorithm. Returns task_ids in dependency order; shorter than `tasks`
// when there is a cycle.
export function topologicalOrder(tasks) {
  const inDegree = new Map(tasks.map((t) => [t.task_id, t.depends_on.length]));
  const children = dependentsMap(tasks);
  const queue = tasks.filter((t) => t.depends_on.length === 0).map((t) => t.task_id);
  const order = [];
  while (queue.length > 0) {
    const id = queue.shift();
    order.push(id);
    for (const child of children.get(id)) {
      inDegree.set(child, inDegree.get(child) - 1);
      if (inDegree.get(child) === 0) queue.push(child);
    }
  }
  return order;
}

export function descendants(tasks, taskId) {
  const children = dependentsMap(tasks);
  const seen = new Set();
  const stack = [...(children.get(taskId) ?? [])];
  while (stack.length > 0) {
    const id = stack.pop();
    if (seen.has(id)) continue;
    seen.add(id);
    stack.push(...children.get(id));
  }
  return [...seen];
}

/**
 * Tasks whose own status is still pending and whose every dependency is done.
 * Status-agnostic on purpose: the caller decides what counts as pending/done.
 * @param {object[]} tasks
 * @param {{ pending: Set<string>, done: Set<string> }} state - sets of task_ids
 */
export function readyTasks(tasks, { pending, done }) {
  return tasks.filter((t) => pending.has(t.task_id) && t.depends_on.every((dep) => done.has(dep)));
}

// Relies on the same-device ordering invariant enforced by validateTaskGraph:
// any later task on this device is necessarily a descendant.
export function isLastTaskOfDevice(tasks, taskId) {
  const task = tasks.find((t) => t.task_id === taskId);
  if (!task) return false;
  const later = new Set(descendants(tasks, taskId));
  return !tasks.some((t) => t.device === task.device && later.has(t.task_id));
}

function dependentsMap(tasks) {
  const children = new Map(tasks.map((t) => [t.task_id, []]));
  for (const task of tasks) {
    for (const dep of task.depends_on) children.get(dep)?.push(task.task_id);
  }
  return children;
}

function ancestorsMap(tasks, order) {
  const byId = new Map(tasks.map((t) => [t.task_id, t]));
  const ancestors = new Map();
  for (const id of order) {
    const set = new Set();
    for (const dep of byId.get(id).depends_on) {
      set.add(dep);
      for (const a of ancestors.get(dep)) set.add(a);
    }
    ancestors.set(id, set);
  }
  return ancestors;
}

function groupByDevice(tasks) {
  const byDevice = new Map();
  for (const task of tasks) {
    if (!byDevice.has(task.device)) byDevice.set(task.device, []);
    byDevice.get(task.device).push(task);
  }
  return byDevice;
}
