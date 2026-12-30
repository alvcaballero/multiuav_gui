// Single source of truth for reconciling a device's three state axes in the client UI:
//   1. Presence (`device.status`: online / offline)
//   2. Vehicle physical state (`position.attributes`: armState, flightPhase, flightMode, vtolState, failsafe)
//   3. Mission / task execution (`missionInfo` from GCS `activeMissions` + vehicle `missionExecState`)
//
// Pure module — tested directly from `server/test/client/test-device-state-client.js`.
import {
  ARM_STATE,
  FLIGHT_MODE,
  FLIGHT_PHASE,
  MISSION_EXEC_STATE,
  VTOL_STATE,
  armLabel,
  missionExecLabel,
  modeLabel,
  phaseLabel,
  vtolLabel,
} from './vehicleState.js';

const ONBOARD_ACTIVE_MISSION_STATES = new Set([
  MISSION_EXEC_STATE.STARTING,
  MISSION_EXEC_STATE.RUNNING,
  MISSION_EXEC_STATE.PAUSED,
  MISSION_EXEC_STATE.RESUMING,
]);

// Avoids printing "Taking off · Takeoff" or "Landing · Land" when mode and phase say the same thing.
const isRedundantMode = (flightPhase, flightMode) =>
  (flightPhase === FLIGHT_PHASE.TAKEOFF && flightMode === FLIGHT_MODE.TAKEOFF) ||
  (flightPhase === FLIGHT_PHASE.LANDING && flightMode === FLIGHT_MODE.LAND);

// The VTOL_STATE to draw as an icon. A plain "MC" says something only about a VTOL: a multirotor can
// report it too (ArduCopter does). FW and the transitions are shown whatever the device says it is.
function vtolMarkOf(vtolState, platform) {
  if (!vtolLabel(vtolState)) return null;
  if (vtolState === VTOL_STATE.MC && platform?.vehicleType !== 'vtol') return null;
  return vtolState;
}

// `withoutVtol`: for the views that draw the VTOL state as an icon.
function formatVehicleSummary(attributes, { withoutVtol = false } = {}) {
  const arm = armLabel(attributes.armState);
  const phase = phaseLabel(attributes.flightPhase);
  const mode = isRedundantMode(attributes.flightPhase, attributes.flightMode)
    ? null
    : modeLabel(attributes.flightMode);
  const vtol = withoutVtol ? null : vtolLabel(attributes.vtolState);
  const parts = [arm, phase, mode, vtol].filter(Boolean);
  return parts.length > 0 ? parts.join(' · ') : null;
}

function resolvePrimaryStatus({ online, linkLostInMission, failsafe, attributes }) {
  if (linkLostInMission) return { text: 'Signal lost', color: 'warning', pulse: true };
  if (!online) return { text: 'Offline', color: 'error', pulse: false };
  if (failsafe) {
    return {
      text: attributes.flightMode === FLIGHT_MODE.EMERGENCY ? 'Emergency' : 'Failsafe',
      color: 'error',
      pulse: true,
    };
  }
  if (attributes.flightMode === FLIGHT_MODE.RTL) {
    return { text: 'Returning', color: 'warning', pulse: true };
  }
  if (attributes.flightPhase === FLIGHT_PHASE.TAKEOFF) {
    return { text: 'Taking off', color: 'info', pulse: true };
  }
  if (attributes.flightPhase === FLIGHT_PHASE.LANDING) {
    return { text: 'Landing', color: 'info', pulse: true };
  }
  if (attributes.flightPhase === FLIGHT_PHASE.IN_AIR) {
    return { text: 'In flight', color: 'success', pulse: true };
  }
  if (attributes.armState === ARM_STATE.ARMED) {
    return { text: 'Armed', color: 'warning', pulse: true };
  }
  return { text: 'Online', color: 'success', pulse: false };
}

const READING_MAX_AGE_MS = 10000;
const TIMED_READINGS = ['gps', 'attitude', 'radio'];

/**
 * A reading the server stamps with `at` (`attributes.gps`, `.attitude`, `.radio`), or null when it stopped while the
 * device kept talking: a frozen one would read as live. Its age is taken against the newest data of the same
 * device, all on the server's clock, so a browser with another time does not matter.
 */
export function freshReading(position, key, maxAgeMs = READING_MAX_AGE_MS) {
  const attributes = position?.attributes ?? {};
  const reading = attributes[key];
  if (!reading) return null;
  const times = TIMED_READINGS.map((name) => attributes[name]?.at);
  times.push(Date.parse(position.deviceTime));
  const newest = Math.max(...times.filter(Number.isFinite));
  return newest - reading.at > maxAgeMs ? null : reading;
}

/**
 * Reconciles presence, vehicle telemetry, and GCS mission/task state for one device.
 *
 * Key invariants:
 * - Offline WITHOUT an active mission never shows stale live flight badges (`Armed`, `In flight`, `Returning`).
 * - Offline WITH an active mission (e.g. a 5 km BVLOS flight temporarily out of radio range) surfaces
 *   `Signal lost`, preserves the active GCS task, and exposes `lastKnownSummary` explicitly labelled as stale.
 * - Failsafe / EMERGENCY outranks normal flight phases when online.
 *
 * @param {object|null|undefined} device
 * @param {object|null|undefined} position
 * @param {{ mission: object, task: object }|null|undefined} [missionInfo]
 */
export function reconcileDeviceState(device, position, missionInfo = null) {
  const attributes = position?.attributes ?? {};
  const online = device?.status === 'online';
  const task = missionInfo?.task ?? null;
  const mission = missionInfo?.mission ?? null;
  const inActiveMission = Boolean(task);
  const linkLostInMission = !online && inActiveMission;
  const failsafe =
    online && (attributes.failsafe === true || attributes.flightMode === FLIGHT_MODE.EMERGENCY);

  const rawVehicleSummary = formatVehicleSummary(attributes);
  const vehicleSummary = online ? rawVehicleSummary : null;
  const lastKnownSummary = linkLostInMission ? rawVehicleSummary : null;
  // For FlightStateMarks. Executing a mission is what the GCS says (its task), never the flight mode: a
  // robot may run a GCS mission in Offboard, or fly in Mission mode a route the GCS did not send.
  const executingGcsMission = task?.status === 'commanded' || task?.status === 'running';
  const vtolMark = online ? vtolMarkOf(attributes.vtolState, device?.platform) : null;
  const compactSummary = online ? formatVehicleSummary(attributes, { withoutVtol: true }) : null;

  const primaryStatus = resolvePrimaryStatus({
    online,
    linkLostInMission,
    failsafe,
    attributes,
  });

  const vehicleExecState = online ? (attributes.missionExecState ?? null) : null;
  const vehicleExecPaused = vehicleExecState === MISSION_EXEC_STATE.PAUSED;
  const hasLinkLostAnomaly = Boolean(task?.anomalies?.includes('LINK_LOST'));

  let missionSummary = null;
  if (task) {
    missionSummary = {
      source: 'gcs',
      mission,
      task,
      paused: vehicleExecPaused,
      linkLost: !online || hasLinkLostAnomaly,
      vehicleExecState,
      vehicleExecLabel: missionExecLabel(vehicleExecState),
      discrepancy:
        online && task.status === 'running' && vehicleExecPaused ? 'Paused on vehicle' : null,
    };
  } else if (online && ONBOARD_ACTIVE_MISSION_STATES.has(vehicleExecState)) {
    missionSummary = {
      source: 'onboard',
      mission: null,
      task: null,
      paused: vehicleExecPaused,
      linkLost: false,
      vehicleExecState,
      vehicleExecLabel: missionExecLabel(vehicleExecState),
      discrepancy: null,
    };
  }

  return {
    online,
    inActiveMission,
    linkLostInMission,
    failsafe,
    primaryStatus,
    vehicleSummary,
    lastKnownSummary,
    executingGcsMission,
    vtolMark,
    compactSummary,
    missionSummary,
    lastUpdate: position?.deviceTime ?? device?.lastUpdate ?? null,
  };
}
