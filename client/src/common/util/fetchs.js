import { routesToTasks, savedPlanIdOf } from './missionConvert';
import { CommandType } from './commandTypes';
import { lowBatteryOfRoots } from './lowBattery';

// Command an already-loaded mission by its id. The mission + tasks were created
// by commandLoadMission; the server commands each LOADED root task and the
// dispatcher runs the rest. Returns { missionId, results: [{ deviceId, taskKey, state, msg }] }.
export const commandMission = async (missionId) => {
  if (missionId == null) {
    throw new Error('No hay misión cargada: cargá o seleccioná una misión antes de comandar');
  }

  const response = await fetch('/api/missions/command', {
    method: 'POST',
    body: JSON.stringify({ missionId }),
    headers: { 'Content-Type': 'application/json' },
  });
  if (response.ok) {
    const myresponse = await response.json();
    if (myresponse.state === 'error') {
      throw new Error(myresponse.msg);
    }
    return myresponse;
  }
  throw new Error('Error in commandMission: ' + (await response.text()));
};

// What the server would refuse in this mission, without loading it (the editor's Validate button):
// the tasks on screen, checked by the same validator the load runs. Resolves to
// { ok, problems: [{ level: 'error' | 'warning', task, device, wp, field, message }] }.
export const checkMission = async (missions) => {
  const data = { name: missions.name, tasks: routesToTasks(missions.route) };
  const response = await fetch('/api/missions/check', {
    method: 'POST',
    body: JSON.stringify(data),
    headers: { 'Content-Type': 'application/json' },
  });
  if (!response.ok) {
    throw new Error((await response.json().catch(() => null))?.error ?? response.statusText);
  }
  return response.json();
};

// The low-battery problems the operator must confirm before this mission is loaded (see `lowBattery.js`). A check
// that cannot be done answers [] on purpose: the load itself says what is wrong with the mission.
export const lowBatteryProblems = async (missions) => {
  const tasks = routesToTasks(missions.route);
  try {
    const { problems } = await checkMission(missions);
    return lowBatteryOfRoots(problems, tasks);
  } catch {
    return [];
  }
};

// Load a mission: creates Mission + every task, and loads the root tasks (no dependencies) on their devices.
// A stored plan nobody edited is flown by its id; anything else is sent as tasks[] (so the dependencies of a plan
// loaded from a task graph survive the round trip) and the server stores it as a new plan.
// Returns { missionId, planId, results: [{ deviceId, name, taskKey, state, msg }], warnings }.
// `allowLowBattery`: the operator confirmed taking off under the battery minimum. It goes in the QUERY: the body is the
// mission itself, which a planner or the LLM may write (the server reads it only from the query).
export const commandLoadMission = async (missions, { allowLowBattery = false } = {}) => {
  const planId = savedPlanIdOf(missions);
  const data =
    planId != null ? { planId } : { name: missions.name, tasks: routesToTasks(missions.route) };

  const response = await fetch(
    `/api/missions/load${allowLowBattery ? '?allowLowBattery=true' : ''}`,
    {
      method: 'POST',
      body: JSON.stringify(data),
      headers: { 'Content-Type': 'application/json' },
    },
  );
  if (response.ok) {
    const myresponse = await response.json();
    if (myresponse.state === 'error') {
      throw new Error(myresponse.msg);
    }
    return myresponse;
  }
  // An invalid task graph comes back as 400 { error, errors }: show the message, not raw JSON.
  const body = await response.text();
  let message = body;
  try {
    message = JSON.parse(body).error ?? body;
  } catch {
    // not JSON — show the body as is
  }
  throw new Error(message);
};

export const addDevice = async (device) => {
  const response = await fetch('/api/devices', {
    method: 'POST',
    body: JSON.stringify(device),
    headers: { 'Content-Type': 'application/json' },
  });
  if (response.ok) {
    const myresponse = await response.json();
    if (myresponse.state === 'error') {
      throw new Error(myresponse.msg);
    }
    return myresponse;
  }
  throw new Error(await response.text());
};

export const commandStopMission = async (devices) => {
  const listDeviceId = Object.values(devices).map((d) => d.id);
  const requests = listDeviceId.map((id) =>
    fetch('/api/commands/send', {
      method: 'POST',
      body: JSON.stringify({ deviceId: id, type: CommandType.STOP_MISSION }),
      headers: { 'Content-Type': 'application/json' },
    }),
  );
  await Promise.all(requests);
};

export const commandPauseMission = async (devices) => {
  const listDeviceId = Object.values(devices).map((d) => d.id);
  const requests = listDeviceId.map((id) =>
    fetch('/api/commands/send', {
      method: 'POST',
      body: JSON.stringify({ deviceId: id, type: CommandType.PAUSE_MISSION }),
      headers: { 'Content-Type': 'application/json' },
    }),
  );
  await Promise.all(requests);
};

export const commandResumeMission = async (devices) => {
  const listDeviceId = Object.values(devices).map((d) => d.id);
  const requests = listDeviceId.map((id) =>
    fetch('/api/commands/send', {
      method: 'POST',
      body: JSON.stringify({ deviceId: id, type: CommandType.RESUME_MISSION }),
      headers: { 'Content-Type': 'application/json' },
    }),
  );
  await Promise.all(requests);
};

export const connectRos = async () => {
  const response = await fetch('/api/rosConnect', {
    method: 'POST',
  });
  if (response.ok) {
    return await response.json();
  }
  throw new Error(await response.text());
};
