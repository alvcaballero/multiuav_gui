// Los encoders reales de cada command (instancia de createCommandRegistry, commandEncoders.js).
//
// Cómo se reconoce cada uno (ver commandEncoders.js):
//   - msgType específico → por msgType: VehicleCommand de PX4, gimbal OSDK/PSDK, los
//     serviceTypes de misión (MISSION_SERVICE_TYPES de mission/missionSymbols.js).
//   - msgType genérico (std_srvs/SetBool, Bool, Trigger…) o sin encoding propio → por la key
//     del endpoint en devices_msg.yaml.
//
// Cada encoder devuelve el CONTENIDO de dominio (qué se manda); la forma que define el msgType
// la arma después models/msgEncode.js, la misma para todo protocolo (commandsModel.sendToDevice).
// Los attributes llegan ya validados y con defaults (command_schema, commandsModel.sendCommand).

import { createCommandRegistry, sequence } from './commandEncoders.js';
import { CommandType } from '../../config/commandTypes.js';
import { PublisherKey, ServiceKey } from '../../config/deviceMsgCatalog.js';
import { buildVehicleCommand, buildGimbalTakeControl } from './vehicleCommand.js';
import { buildMavlinkCommand, MAVLINK_COMMAND_TYPES } from './mavlinkCommand.js';
import { normalizeMission } from '../mission/taskGraph.js';
import { AEROSTACK2_MISSION, MISSION_SERVICE_TYPES } from '../mission/missionSymbols.js';

export const commandRegistry = createCommandRegistry();
const { register, registerLocal } = commandRegistry;

const GIMBAL_MSG_TYPES = ['dji_osdk_ros/GimbalAction', 'psdk_interfaces/msg/GimbalRotation'];
const PX4_VEHICLE_COMMAND = 'px4_msgs/msg/VehicleCommand';

// encodeMsg lo vuelve el request vacío ({}). Sobre std_srvs/SetBool o Bool eso es `data: false`,
// y es intencional: los services sin argumentos no miran `data` (CommandMission, que sí lo
// necesita, manda { data: true } con su propio encoder).
const noRequest = () => undefined;
const passAttributes = ({ attributes }) => attributes;

// ─── local ────────────────────────────────────────────────────────────────────
// Sin imports de controllers: category.js carga este módulo para validar al boot. Las
// dependencias llegan en el ctx (commandsModel.sendCommand pasa `positions`).
registerLocal(CommandType.SET_LOCAL_ORIGIN, async ({ deviceId, positions }) => {
  const position = await positions.getByDeviceId(deviceId);
  if (position?.attributes?.localOrigin) {
    return { state: 'error', msg: 'Local origin not set: this vehicle reports its own, and the GCS follows it' };
  }
  positions.updatePosition({ deviceId, setHome: true });
  return { state: 'success', msg: 'Local origin set in the GCS' };
});

// ─── flight: PX4 VehicleCommand ───────────────────────────────────────────────
for (const type of [
  CommandType.TAKEOFF,
  CommandType.LAND,
  CommandType.RETURN_HOME,
  CommandType.HOLD,
  CommandType.ARM,
  CommandType.DISARM,
  CommandType.KILL_MOTORS,
  CommandType.MOVE_RELATIVE,
]) {
  register(type, { msgType: PX4_VEHICLE_COMMAND }, ({ attributes, position }) =>
    buildVehicleCommand({ type, attributes, position })
  );
}
// Gimbal: primero la GCS toma el control del gimbal manager (si no, PX4 responde DENIED) y
// después mueve; completa el eje que no viene con la telemetría, igual que en DJI (gimbalRequest).
register(CommandType.GIMBAL, { msgType: PX4_VEHICLE_COMMAND }, (ctx) =>
  sequence([
    buildGimbalTakeControl({ position: ctx.position }),
    buildVehicleCommand({ type: CommandType.GIMBAL, attributes: gimbalRequest(ctx), position: ctx.position }),
  ])
);

// ─── gimbal ───────────────────────────────────────────────────────────────────
// Objeto de dominio NEUTRO: ángulos ABSOLUTOS en grados; msgEncode.js lo traduce por msgType.
// Los dos wire formats llevan siempre los 3 ejes: el eje que no viene se completa con el
// ángulo actual (attributes.gimbal = [pitch, roll, yaw]). El roll no es un param del command:
// sale siempre de la telemetría. Sin telemetría de gimbal (attributes.gimbal null) no hay ángulo
// actual del que completar: el command tiene que traer los dos ejes (pitch y yaw), si no se
// rechaza en vez de mandar 0 como si el gimbal estuviera centrado; el roll sale 0. Lo mismo vale
// para un eje suelto: una fuente que no informa el yaw deja `gimbal[2]` en null, y ese yaw tampoco
// se inventa. Un reset no necesita ejes.
function gimbalRequest({ attributes = {}, position }, reset = false) {
  const current = position?.attributes?.gimbal;
  const [pitch, roll, yaw] = Array.isArray(current) ? current : [null, null, null];
  const missing = [
    ['pitch', pitch],
    ['yaw', yaw],
  ]
    .filter(([axis, known]) => attributes[axis] == null && known == null)
    .map(([axis]) => axis);
  if (!reset && missing.length > 0) {
    const why = Array.isArray(current) ? 'The gimbal has not reported its' : 'No gimbal telemetry yet:';
    throw new Error(`${why} send pitch and yaw both (missing ${missing.join(' and ')})`);
  }
  return {
    reset,
    pitch: attributes.pitch ?? pitch ?? 0,
    roll: roll ?? 0,
    yaw: attributes.yaw ?? yaw ?? 0,
  };
}
register(CommandType.GIMBAL, { msgType: GIMBAL_MSG_TYPES }, (ctx) => gimbalRequest(ctx));

// ─── flight: MAVLink (PX4 / ArduPilot) ────────────────────────────────────────
// The endpoint's msgType is the dialect (mavlinkCommand.js). Gimbal fills the missing axis from
// the telemetry, as the other gimbals do.
for (const [dialect, types] of Object.entries(MAVLINK_COMMAND_TYPES)) {
  for (const [type, key] of Object.entries(types)) {
    register(type, { key, msgType: dialect }, (ctx) => {
      const attributes = type === CommandType.GIMBAL ? gimbalRequest(ctx) : ctx.attributes;
      const content = buildMavlinkCommand({ dialect, type, attributes, position: ctx.position });
      return Array.isArray(content) ? sequence(content) : content;
    });
  }
}
register(CommandType.GIMBAL_PITCH, { msgType: GIMBAL_MSG_TYPES }, (ctx) => gimbalRequest(ctx));
register(CommandType.RESET_GIMBAL, { msgType: GIMBAL_MSG_TYPES }, (ctx) => gimbalRequest(ctx, true));

// ─── mission ──────────────────────────────────────────────────────────────────

/**
 * La task de UN device dentro de una misión (cualquier forma que acepte normalizeMission:
 * tasks[], route[] o un route[] pelado).
 * Una misión con varias tasks para el device se rechaza en vez de adivinar cuál volar.
 * `vehicleType` (el del device model, VEHICLE_TYPE) viaja como `vehicle_type` cuando se conoce:
 * el encoder MAVLink rechaza items VTOL en lo que no es un VTOL.
 */
export function missionTaskForDevice(missionData, device, vehicleType = null) {
  if (missionData == null || (Array.isArray(missionData) && missionData.length === 0)) {
    throw new Error('no mission');
  }
  const mission = normalizeMission(Array.isArray(missionData) ? { route: missionData } : missionData);
  const deviceTasks = mission.tasks.filter((t) => t.device === device.name);
  if (deviceTasks.length === 0) throw new Error(`device ${device.name} has no task in this mission`);
  if (deviceTasks.length > 1) {
    const ids = deviceTasks.map((t) => t.task_id).join(', ');
    throw new Error(`device ${device.name} has several tasks (${ids}); load one task at a time`);
  }
  // `on_failure` is the GCS's policy, not something a vehicle flies.
  const { on_failure: _policy, ...task } = deviceTasks[0];
  return { ...task, uav_type: device.category, ...(vehicleType ? { vehicle_type: vehicleType } : {}) };
}

register(CommandType.LOAD_MISSION, { msgType: MISSION_SERVICE_TYPES }, ({ attributes, device, vehicleType }) =>
  missionTaskForDevice(attributes, device, vehicleType)
);
register(CommandType.COMMAND_MISSION, { key: ServiceKey.COMMAND_MISSION }, () => ({ data: true }));
register(CommandType.UPLOAD_MISSION, { key: ServiceKey.UPLOAD_MISSION }, passAttributes);
register(CommandType.PAUSE_MISSION, { key: ServiceKey.PAUSE_MISSION }, noRequest);
register(CommandType.RESUME_MISSION, { key: ServiceKey.RESUME_MISSION }, noRequest);
register(CommandType.STOP_MISSION, { key: ServiceKey.STOP_MISSION }, noRequest);

// Aerostack2: every order is the same message on the same topic, so the key says which one, and what comes out is the
// ORDER: aerostack2Link.js turns it into messages with the state of the drone and waits for its answer (commands.js).
for (const [type, key, order] of [
  [CommandType.COMMAND_MISSION, PublisherKey.COMMAND_MISSION, 'start'],
  [CommandType.PAUSE_MISSION, PublisherKey.PAUSE_MISSION, 'pause'],
  [CommandType.RESUME_MISSION, PublisherKey.RESUME_MISSION, 'resume'],
  [CommandType.STOP_MISSION, PublisherKey.STOP_MISSION, 'stop'],
  [CommandType.LAND, PublisherKey.LAND, 'land'],
  [CommandType.RETURN_HOME, PublisherKey.RETURN_HOME, 'home'],
]) {
  register(type, { key, msgType: AEROSTACK2_MISSION }, () => ({ order }));
}
register(
  CommandType.LOAD_MISSION,
  { key: PublisherKey.CONFIGURE_MISSION, msgType: AEROSTACK2_MISSION },
  ({ attributes, device, vehicleType }) => ({ order: 'load', task: missionTaskForDevice(attributes, device, vehicleType) })
);

// ─── camera ───────────────────────────────────────────────────────────────────
register(CommandType.SETUP_CAMERA, { key: ServiceKey.SETUP_CAMERA }, passAttributes);
register(CommandType.CAMERA_FILE_LIST, { key: ServiceKey.CAMERA_FILE_LIST }, passAttributes);
register(CommandType.CAMERA_FILE_DOWNLOAD, { key: ServiceKey.CAMERA_FILE_DOWNLOAD }, passAttributes);
register(CommandType.SYNC_FILES, { key: ServiceKey.SYNC_FILES }, noRequest);

// ─── flight: navegación / threat ──────────────────────────────────────────────
register(CommandType.NAVIGATE_TO_POSE, { key: ServiceKey.NAVIGATE_TO_POSE }, passAttributes);
register(CommandType.THREAT_CONFIRMATION, { key: ServiceKey.THREAT_CONFIRMATION }, noRequest);
register(CommandType.THREAT_DEFUSE, { key: ServiceKey.THREAT_DEFUSE }, noRequest);
