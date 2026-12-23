// A drone's flight budget, the same simple energy model the planner_sandbox plans with
// (gcs_eevee_assistant: agents/assistant/agent/subagents/planner_sandbox/sandbox/workspace/lib/energy.py;
// llm_planner_gcs: docs/insem/temas-abiertos.md › T18, T19). KEEP THE CONSTANTS IN STEP WITH THAT FILE: the GCS
// refuses a drone with this model before the planner budgets its flights with that one.
//
//   available minutes = flight_time_min × battery / 100 × (1 − RESERVE)
//
// Pure. A device is what convert/geodetic-to-xyz builds: `{ vehicle: planningProfileOf(device), batteryLevel }`.

export const DEFAULT_FLIGHT_TIME_MIN = 40;
export const RESERVE = 0.2;
export const DEFAULT_SPEED = 5; // m/s, for a model that declares no mission speed

/** Nominal minutes on a full battery (`battery.flight_time_min` of its model), the default when it declares none. */
export function flightTimeMin(device) {
  const value = device?.vehicle?.battery?.flight_time_min;
  return typeof value === 'number' && value > 0 ? value : DEFAULT_FLIGHT_TIME_MIN;
}

/** The battery (%) the drone reports now; 100 with no reading (fail-open, like `batteryProblems`). */
export function batteryNow(device) {
  const level = device?.batteryLevel;
  return typeof level === 'number' && Number.isFinite(level) ? Math.min(Math.max(level, 0), 100) : 100;
}

/**
 * The speed (m/s) the drone flies to its targets and back: the model's `navigation` (transit), else its `mission`,
 * else the default. Not the inspection speed: the reach check is the trip there and back, which is transit.
 */
export function transitSpeed(device) {
  const speeds = device?.vehicle?.speeds ?? {};
  for (const value of [speeds.navigation, speeds.mission]) if (typeof value === 'number' && value > 0) return value;
  return DEFAULT_SPEED;
}

/** Minutes one flight may last taking off with `battery` %. */
export function availableMin(device, battery = batteryNow(device)) {
  return (flightTimeMin(device) * battery) / 100 * (1 - RESERVE);
}

/**
 * Whether the drone can reach a point `distanceM` away and come back on the battery it has NOW (T19): an optimistic
 * bound, with no inspection time and no detour. Failing it means it certainly cannot do the mission; passing it does
 * not mean it can (the planner's endurance check sees the rest).
 * @returns {{ reachable: boolean, roundTripMin: number, availableMin: number, fullMin: number, battery: number, speed: number }}
 */
export function reach(device, distanceM) {
  const speed = transitSpeed(device);
  const battery = batteryNow(device);
  const roundTripMin = (2 * distanceM) / speed / 60;
  const available = availableMin(device, battery);
  return {
    reachable: roundTripMin <= available,
    roundTripMin,
    availableMin: available,
    fullMin: availableMin(device, 100),
    battery,
    speed,
  };
}
