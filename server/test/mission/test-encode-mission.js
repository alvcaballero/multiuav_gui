import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { encodeMsg } from '../../models/msgEncode.js';

// ─── Fixtures ─────────────────────────────────────────────────────────────────

// Route mínima compartida: 2 waypoints, acciones photo + gimbal
const BASE_WP = [
  {
    pos: [38.13898041, -3.17466429, 9],
    action: { photo: 0, gimbal: -90 },
    yaw: 153.6,
  },
  {
    pos: [38.13816516, -3.17414854, 29.19],
    speed: 5,
  },
];

const BASE_ATTRS = {
  mode_landing: 2,
  mode_yaw: 2,
  mode_gimbal: 0,
  idle_vel: 7,
  max_vel: 12,
  mode_trace: 2,
  mode_speed: 1,
};

function makeRoute(uav_type, attrs = BASE_ATTRS, wp = BASE_WP) {
  return { uav: 'uav1', uav_type, params: attrs, wp };
}

// ─── ROS1: aerialcore_common/ConfigMission ────────────────────────────────────

describe('encodeMsg — ROS1 (aerialcore_common/ConfigMission)', () => {
  const route = makeRoute('dji_M210_noetic');
  const msgType = 'aerialcore_common/ConfigMission';

  test('devuelve type=waypoint', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.type, 'waypoint');
  });

  test('waypoints tienen la forma correcta (lat/lon/alt)', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.waypoint.length, 2);
    assert.ok('latitude' in result.waypoint[0]);
    assert.ok('longitude' in result.waypoint[0]);
    assert.ok('altitude' in result.waypoint[0]);
    assert.equal(result.waypoint[0].latitude, 38.13898041);
    assert.equal(result.waypoint[0].longitude, -3.17466429);
    assert.equal(result.waypoint[0].altitude, 9);
  });

  test('velocidades: idleVel y maxVel de params', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.idleVel, 7);
    assert.equal(result.maxVel, 12);
  });

  test('speed usa idle_vel en wp sin speed, y speed explícita en wp con speed', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.speed.data[0], 7); // wp[0] sin speed → idle_vel
    assert.equal(result.speed.data[1], 5); // wp[1] speed: 5
  });

  test('sin mode_speed 1 (ausente o 0) se ignora wp.speed: todo a idle_vel', () => {
    const { mode_speed, ...absent } = BASE_ATTRS;
    for (const attrs of [absent, { ...BASE_ATTRS, mode_speed: 0 }]) {
      const result = encodeMsg(msgType, makeRoute('dji_M210_noetic', attrs));
      assert.deepEqual(result.speed.data, [7, 7]);
    }
  });

  test('yaw se recoge del wp', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.yaw.data[0], 153.6);
    assert.equal(result.yaw.data[1], 0); // wp[1] sin yaw → 0
  });

  test('campos del wp en null (como los emite el MIP planner) toman el default', () => {
    const wp = [{ pos: [1, 2, 3], yaw: null, gimbal: null, speed: null, action: null }];
    const result = encodeMsg(msgType, makeRoute('dji_M210_noetic', BASE_ATTRS, wp));
    assert.equal(result.yaw.data[0], 0);
    assert.equal(result.speed.data[0], 7); // idle_vel
    assert.equal(result.gimbalPitch.data[0], 0);
    assert.deepEqual(result.commandList.data, Array(10).fill(0));
  });

  test('commandList y commandParameter son arrays aplanados de longitud 20 (2 wp × 10)', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.commandList.data.length, 20);
    assert.equal(result.commandParameter.data.length, 20);
  });

  test('modos de vuelo de params', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.yawMode, 2);
    assert.equal(result.finishAction, 2);
    assert.equal(result.traceMode, 2);
  });

  test('atributos con defaults del YAML cuando params está vacío (SSOT)', () => {
    // 'default' profile exposes mode_yaw/mode_trace/mode_landing/idle_vel (no max_vel).
    const emptyRoute = makeRoute('dji_M210_noetic', {});
    const result = encodeMsg(msgType, emptyRoute);
    assert.equal(result.idleVel, 2);
    assert.equal(result.yawMode, 0);
    assert.equal(result.finishAction, 2);
  });

  test('un perfil v2 sí aporta max_vel por defecto', () => {
    const emptyRoute = makeRoute('dji_M300', {});
    const result = encodeMsg(msgType, emptyRoute);
    assert.equal(result.maxVel, 12);
  });

  test('msg null devuelve {}', () => {
    const result = encodeMsg(msgType, null);
    assert.deepEqual(result, {});
  });
});

// ─── ROS2: muav_gcs_interfaces/srv/LoadMission ───────────────────────────────

describe('encodeMsg — ROS2 (muav_gcs_interfaces/srv/LoadMission)', () => {
  const route = makeRoute('px4_ros2');
  const msgType = 'muav_gcs_interfaces/srv/LoadMission';

  test('tiene wrapper request', () => {
    const result = encodeMsg(msgType, route);
    assert.ok('request' in result);
  });

  test('request tiene campos ROS2 en snake_case', () => {
    const { request } = encodeMsg(msgType, route);
    assert.ok('vel_max' in request);
    assert.ok('vel_idle' in request);
    assert.ok('yaw_mode' in request);
    assert.ok('trace_mode' in request);
    assert.ok('finish_action' in request);
    assert.ok('command_list' in request);
    assert.ok('command_parameter' in request);
  });

  test('waypoints correctos dentro de request', () => {
    const { request } = encodeMsg(msgType, route);
    assert.equal(request.waypoint.length, 2);
    assert.equal(request.waypoint[0].latitude, 38.13898041);
  });
});

// ─── PSDK: psdk_interfaces/srv/InitWaypointV2Setting ─────────────────────────

describe('encodeMsg — PSDK (psdk_interfaces/srv/InitWaypointV2Setting)', () => {
  const route = makeRoute('dji_M300_PSDK');
  const msgType = 'psdk_interfaces/srv/InitWaypointV2Setting';

  test('tiene waypoint_v2_init_settings en la raíz', () => {
    const result = encodeMsg(msgType, route);
    assert.ok('waypoint_v2_init_settings' in result);
  });

  test('mission tiene el número correcto de waypoints', () => {
    const result = encodeMsg(msgType, route);
    const { waypoint_v2_init_settings } = result;
    assert.equal(waypoint_v2_init_settings.mission.length, 2);
    assert.equal(waypoint_v2_init_settings.miss_total_len, 2);
  });

  test('waypoint PSDK tiene campos DJI correctos', () => {
    const result = encodeMsg(msgType, route);
    const wp0 = result.waypoint_v2_init_settings.mission[0];
    assert.ok('longitude' in wp0);
    assert.ok('latitude' in wp0);
    assert.ok('relative_height' in wp0);
    assert.ok('waypoint_type' in wp0);
    assert.ok('heading_mode' in wp0);
    assert.ok('auto_flight_speed' in wp0);
    assert.equal(wp0.latitude, 38.13898041);
    assert.equal(wp0.relative_height, 9);
  });

  test('heading viene del yaw del wp', () => {
    const result = encodeMsg(msgType, route);
    assert.equal(result.waypoint_v2_init_settings.mission[0].heading, 153.6);
    assert.equal(result.waypoint_v2_init_settings.mission[1].heading, 0); // wp[1] sin yaw
  });

  test('speed per-waypoint: usa idle cuando no hay speed, explícita cuando la hay', () => {
    const result = encodeMsg(msgType, route);
    const mission = result.waypoint_v2_init_settings.mission;
    assert.equal(mission[0].auto_flight_speed, 7); // wp[0] sin speed → idle_vel
    assert.equal(mission[1].auto_flight_speed, 5); // wp[1] speed: 5
    // DJI: 0 = usar la velocidad del waypoint, 1 = la de la misión
    assert.equal(mission[1].config.use_local_cruise_vel, 0);
    assert.equal(mission[0].config.use_local_cruise_vel, 1);
  });

  test('modos de vuelo de params: finished_action, max_flight_speed', () => {
    const result = encodeMsg(msgType, route);
    const init = result.waypoint_v2_init_settings;
    assert.equal(init.finished_action, 2);
    assert.equal(init.max_flight_speed, 12);
    assert.equal(init.auto_flight_speed, 7);
  });

  test('actions se generan para wp con acciones PSDK válidas (photo, gimbal)', () => {
    const result = encodeMsg(msgType, route);
    const actions = result.waypoint_v2_init_settings.actions;
    assert.ok(actions.length > 0);
    assert.equal(result.action_num, actions.length);
    // cada action tiene action_id incremental
    actions.forEach((a, i) => assert.equal(a.action_id, i));
  });

  test('wp sin acciones no genera actions', () => {
    const routeNoActions = makeRoute('dji_M300_PSDK', BASE_ATTRS, [
      { pos: [38.0, -3.0, 10] },
      { pos: [38.1, -3.1, 20] },
    ]);
    const result = encodeMsg(msgType, routeNoActions);
    assert.equal(result.waypoint_v2_init_settings.actions.length, 0);
    assert.equal(result.action_num, 0);
  });

  test('lanza RangeError si mode_yaw tiene valor inválido (sin símbolo en el catálogo)', () => {
    const badRoute = makeRoute('dji_M300_PSDK', { ...BASE_ATTRS, mode_yaw: 99 });
    assert.throws(() => encodeMsg(msgType, badRoute), {
      name: 'RangeError',
      message: /mode_yaw=99/,
    });
  });

  test('lanza RangeError si mode_landing tiene valor inválido (sin símbolo en el catálogo)', () => {
    const badRoute = makeRoute('dji_M300_PSDK', { ...BASE_ATTRS, mode_landing: 99 });
    assert.throws(() => encodeMsg(msgType, badRoute), {
      name: 'RangeError',
      message: /mode_landing=99/,
    });
  });
});

// ─── Servicios no-misión (passthrough / vacío) ────────────────────────────────

describe('encodeMsg — servicios no-misión', () => {
  test('std_srvs/TriggerRequest devuelve {}', () => {
    const result = encodeMsg('std_srvs/TriggerRequest', {});
    assert.deepEqual(result, {});
  });

  test('psdk_interfaces/srv/StartWaypointV2Mission devuelve {}', () => {
    const result = encodeMsg('psdk_interfaces/srv/StartWaypointV2Mission', { data: true });
    assert.deepEqual(result, {});
  });

  test('geometry_msgs/Twist hace passthrough con defaults', () => {
    const result = encodeMsg('geometry_msgs/Twist', { linear: { x: 1, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0.5 } });
    assert.equal(result.linear.x, 1);
    assert.equal(result.angular.z, 0.5);
  });

  test('tipo desconocido devuelve el msg tal cual', () => {
    const msg = { foo: 'bar' };
    const result = encodeMsg('unknown/Type', msg);
    assert.deepEqual(result, msg);
  });
});
