import { routesToTasks } from './missionConvert';
import { CommandType } from './commandTypes';
import { lowBatteryOfRoots } from './lowBattery';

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
