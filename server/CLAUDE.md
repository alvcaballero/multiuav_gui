# Server CLAUDE.md

## Directory Structure

```
server/
├── server.js                    # Main entry point (Express app initialization)
├── package.json                 # Dependencies (Express, Sequelize, ROSLIB, LLM SDKs, etc.)
├── Dockerfile                   # Docker container configuration
├── .env                         # Environment configuration (PORT, DB, ROS, LLM, etc.)
├── WebsocketManager.js          # Client WebSocket transport (raw, no business logic)
├── WebsocketInboundRouter.js    # INBOUND_MAP: routes client WS messages by `type` to controllers
├── routes/                      # Express route definitions (API endpoints)
├── controllers/                 # Request handlers (business logic delegation)
├── models/                      # Core business logic, one subfolder per domain
│   ├── ros/                     # ROS1/ROS2 integration (facade + transport primitives, see below)
│   ├── flatbuffer/              # FlatBuffer device protocol (FlatbufferServer, fbEncode/fbDecode)
│   ├── mqtt/                    # MQTT device protocol (MqttServer, mqttTopics)
│   ├── mavlink/                 # MAVLink device protocol (MavlinkServer, links, mavlinkMessages)
│   ├── lidar/                   # On-demand 3D point cloud for a viewer: PointCloud2 parse, reduce by level, binary frame (see On-demand slots)
│   ├── gateways/                # One command gateway per device protocol (see Device Communication Protocols)
│   ├── chat/                    # LLM chat: legacy/ (own turn loop + providers), eve/ (eve bridge), shared stores and registries, agents/ (see below)
│   ├── commands/                # Device commands: sendCommand, command schema, encoder registry, PX4 VehicleCommand builder
│   ├── mission/                 # Mission/route state machines, XYZ<->geodetic conversion, encoders
│   ├── collision/                # UAV-to-UAV (4D, "inter-route") and obstacle collision detection/validation
│   ├── terrain/                 # Terrain elevation behind a provider factory (opentopodata, none): the mission validator's clearance check and the map profile (see Mission safety)
│   ├── radio/                   # Link quality per drone: SNR from the Ubiquiti AP over SNMP + ping to the onboard computer (see Radio link quality)
│   ├── markers/                 # Inspection element catalog: bases, groups, items, assignments
│   └── positions/               # Position cache, history sampler, broadcast batcher
├── schemas/                     # Data schemas
│   ├── database/                # Sequelize ORM models (see Database Models below)
│   └── zod/                     # Zod validation schemas
├── subscribers/                 # EventBus subscribers (outbound WS adapters)
├── common/                      # Shared utilities (eventBus, logger, sequelize, FTP/SFTP, geo)
├── middlewares/                 # Express middlewares
├── config/                      # Configuration files (config.js is the env-var SSOT)
├── scripts/                     # One-off maintenance/migration scripts
├── fbmsglib/                    # FlatBuffer message library (generated + schema)
├── test/                        # Node test-runner suites, API fixtures, E2E scripts
├── views/                       # Server-rendered views
├── resources/                   # Static resources
├── logs/                        # Log file output
└── data/                        # Runtime data storage (SQLite DB, element-type assets, etc.)
```

## Architecture Overview

### Communication Architecture

**Three-Layer WebSocket System:**

1. **Client WebSocket** (`/api/socket`): Server → Browser clients

   - Managed by `WebsocketManager.js`in server and `SocketController.jsx`in client
   - Broadcasts position updates (2s interval), server state (10s interval)
   - JSON message format with type-based Redux dispatch
   - Auto-reconnect with backoff: 2 s, doubling up to 30 s (`client/src/common/util/reconnectDelay.js`)
   - Camera frames are the exception: they're raw **binary** WS messages, not JSON
     (see `subscribers/cameraStreamSubscriber.js`) — pushed the moment ROS publishes
     a new frame, not on the polling interval. Wire format: `[1 byte msgType][1 byte
     len(deviceId)][deviceId UTF-8][JPEG bytes]`. The client (`SocketCameraCanvas.jsx`)
     reads them straight off `window.websocket`, outside Redux.

2. **ROS WebSocket** (`ws://127.0.0.1:9090`): ROS Bridge → Server

   - Uses ROSLIB via the `models/ros/` module (facade `models/ros/ros.js`)
   - Auto-subscribes to device topics based on `devices_msg.yaml` configuration
   - Decodes ROS messages via `models/msgDecode.js` into internal position/status format
   - Auto-reconnects every 30s on disconnect (see `models/ros/rosConnection.js`)

3. **Device WebSocket** (FlatBuffer protocol): Server → UAV Fleet
   - Alternative to ROS for direct fleet communication
   - Binary FlatBuffer encoding via `models/flatbuffer/FlatbufferServer.js` (started from `server.js` via `initFlatbufferServer(8082)`; encode/decode live in `fbEncode.js`/`fbDecode.js`)
   - Used for non-ROS devices or optimized network communication

**EventBus Pattern (outbound):**
All state changes flow through a central EventBus (`common/eventBus.js`):

```
Business Logic / scheduler → eventBus.emitSafe() → WebSocketSubscriber
(OUTBOUND_MAP: event → payload) → wsController.sendMessage() → Clients
```

The periodic scheduler (`websocketController.updateserver`, 10s) is a plain event
producer for `DEVICE_UPDATED`/`SERVER_UPDATED` — it no longer touches the socket.
The `WebSocketSubscriber` is the single outbound adapter for JSON — its
`OUTBOUND_MAP` transforms are pure `(data) => payload`, no binary payloads allowed
there by design.

Positions are NOT polled from a full snapshot, but they ARE batched — one
`POSITION_UPDATED` broadcast per tick with every device that changed since the
last one, not a message per device and not the whole cache:

```
positionsController.updatePosition() → positionBroadcastBatcher.stage(position)  (every ROS/FlatBuffer message, up to 50 Hz/device)
positionBroadcastBatcher timer (WS_POSITIONS_INTERVAL_MS) → eventBus.emitSafe(POSITION_UPDATED, [...changedDevices])
→ WebSocketSubscriber → wsController.sendMessage() → Clients
```

`positionBroadcastBatcher` (`models/positions/positionBroadcastBatcher.js`,
started/stopped from `server.js` like `positionHistorySampler`) holds a `Map`
keyed by `deviceId`: `stage()` just overwrites that device's entry with its
current merged state (from `positionsModel`, not the raw ROS message — a single
message may carry only a subset of fields, e.g. battery-only). A fixed timer at
`WS_POSITIONS_INTERVAL_MS` (default 500ms → 2 Hz) drains the whole map into one
`POSITION_UPDATED` emit and clears it. This buffer does double duty: it caps each
device to at most one broadcast per tick (dead-band by time, same idea as
`positionHistorySampler`) AND groups whichever devices changed in that window into
a single WS message/React re-render, instead of one per device. The client's
`updatePositions` reducer upserts by `deviceId`, so a partial batch (not all
devices) is fine. A client that just connected gets the full snapshot once via
`WelcomeMessage`, which bypasses this event entirely (sent directly, not through
`OUTBOUND_MAP`).

Camera follows the same per-message shape, binary instead of JSON:

```
positionsController.updateCamera() → eventBus.emitSafe(CAMERA_RECEIVED) → CameraStreamSubscriber
→ encodeCameraFrame() → wsController.broadcastCameraFrame() → Clients (a client with >1 MB buffered skips the frame)
```

`CAMERA_RECEIVED` fires per-message, straight from the ROS ingestion callback
(`models/ros/ros.js`'s `onCamera`) — same pattern as `POSITION_RECEIVED`, just for
cámara, and unbatched — every frame goes out immediately, no `positionBroadcastBatcher` equivalent. `CameraStreamSubscriber`
(`subscribers/cameraStreamSubscriber.js`) is the only place that knows the wire
format; `websocketController.setupWelcomeMessage()` reuses its `encodeCameraFrame()`
to unicast whatever's cached to a client that just connected, so it doesn't wait for
the next ROS frame to see something.

**Inbound routing:**
Client messages are delegated raw by `WebsocketManager` to `WebsocketInboundRouter`
(`INBOUND_MAP: type → handler`), which dispatches the command directly (e.g.
`CHAT_USER_MESSAGE` → `chatController.processMessage`). The transport knows no
business types. Any reply back to the client goes out via the EventBus → subscriber.

**Targeted outbound + raw inspector:** each WS connection gets an ephemeral `id`
(`WebsocketManager.clients`, removed on `close`; `sendTo(id, msg)`). An `OUTBOUND_MAP`
transform may return `toClient(clientId, payload)` instead of a plain payload to send to
that ONE client rather than broadcast (`websocketSubscriber.js`, `Targeted`). First user:
the raw message inspector (`models/inspect/rawTap.js`). A client sends `raw:subscribe
{deviceId, slot}` / `raw:unsubscribe`; ros.js and MqttServer call `rawTap.publish()` with
the message BEFORE the decode; `rawTap` emits `RAW_MESSAGE` only when somebody is
subscribed, at most once per `WS_RAW_INSPECT_INTERVAL_MS` per client and slot, and the client
receives `{ raw: {deviceId, slot, transport, ts, data} }`. Inside a window the first message goes
out at once and the NEWEST one goes out when it closes; the ones in between are dropped (a state
change that arrives right after another message of its slot must not be lost). Every
`raw:subscribe` is answered with `{ rawStatus: {deviceId, slot, ok, reason?} }` (`RAW_STATUS`,
same targeted path; reasons in `RAW_REJECT`: `invalid`, `not_inspectable`, `too_many` — a client may
hold 8 subscriptions). Subscriptions die with the socket (`onClientClose`). `rawTap` also keeps the
NEWEST message of every slot (camera excluded), subscribed or not, and the router replays it right
after an accepted `RAW_STATUS` (`replayLast`) as `{ ..., cached: true, ageMs }`: without it an
event-driven slot (`vehicle_command_ack`, `threat`) showed nothing until the next event. `ts` is the
ARRIVAL time; `ageMs` is computed on the server so the client clock does not matter. A lazy `raw`
(robofleet, MAVLink) stays UNRESOLVED in the cache, holding its buffer, until a client receives it
(one buffer per device and slot); it is then resolved once and the thunk dropped.
`test/infra/test-raw-inspector-ws.js` runs the whole path with real `ws` clients. The `camera`
slot is not inspectable. FlatBuffer is tapped too (`FlatbufferServer._onMessage`): there the
`slot` is looked up in the device's category (`slotOfTopic`: the `subscribers` key whose `name` is
the topic, same `'/<device>' + name` rule as ROS; the `simulationFB` category declares what
fbDecode understands today). A topic the category does not declare keeps its own name without the
device prefix. **Decoding goes through the category too** (`decodeFbViaCategory`): the message is
unpacked into the ROS message it carries (`fbMsgAsRos`: `.msg` field names, no robofleet metadata)
and handed to the same `msgDecode` registry as rosbridge/MQTT, so ROS is the reference and a
robofleet device decodes like a ROS one. Only a topic the category does not declare (a bridge not
renamed yet), a type mismatch or the camera slot falls back to the old per-type `decodeFbMsg`;
that fallback is meant to disappear once the bridge publishes the `devices_msg` names. The `.msg`
name of each generated field is read from the `.fbs` (`rosFieldName`): flatc camelCases
`frame_id` but keeps DJI's `curWaypointIndex`, so it cannot be guessed. Constants declared inside
a table (`HEALT_WORKING` in ObstacleInfo, which flatc makes a real field) are dropped. Never edit a
`.fbs` to fix that: removing a field renumbers the vtable and breaks the bridge. `raw`
is a function that `rawTap` runs lazily (`unpackFbMsg`, `models/flatbuffer/fbUnpack.js`): it
resolves the class from the ROS type (`pkg/Name` → `fb[pkg][Name]`, no table to maintain; a type
the lib does not have comes back as hex) and unpacks it with the object API of `fbmsglib`.

Key events: `MISSION_PLAN_SHOWN`, `MISSION_UPDATED`, `TASK_UPDATED` (WS `taskUpdated`; also consumed by `missionWpTracking` and `taskDispatcher`), `POSITION_UPDATED`, `CAMERA_RECEIVED`, `DEVICE_UPDATED`, `CHAT_CREATED`

### Database Models

Location: `server/schemas/database/`

**Existing Models** (`schemas/database/index.js` is the barrel — register new ones there):

| Model            | Purpose                                                |
| ---------------- | ------------------------------------------------------- |
| User              | Auth/user registry                                     |
| Device            | UAV registry                                           |
| MissionRequest    | WHAT was asked (objective, locations, planner, `externalId`), who asked (`requestedBy`) and whether it got a plan |
| MissionPlan       | HOW to do it: the task graph. Never edited. `requestId` = the request it answers, null if nobody asked (drawn by hand, saved by an agent). `warnings` = what its planner warned about |
| Mission           | One EXECUTION of a plan (`planId`, always): status, devices, results |
| MissionTask       | One node of the mission's task graph (`taskKey`, `dependsOn`, `action`) |
| PositionHistory   | Sampled position history for the map's time slider      |
| File              | Downloaded mission artifacts (logs, images), `taskId` → MissionTask |
| Event             | Device/mission event log                                |
| Geofence          | Geofence polygons                                       |
| Chat              | LLM chat session                                        |
| ChatMessage       | Individual chat turn (user/assistant/tool)              |
| ChatUsage         | Per-request/turn/chat LLM token usage, latency, prompt hash |
| ChatToolRun       | One row per tool call the legacy chat dispatched (duration, status, error type) |
| ElementType       | Inspection element type catalog (icon + 3D model)       |
| ElementGroup      | Group of inspection items (e.g. one wind turbine)       |
| ElementItem       | Individual inspection viewpoint within a group          |
| Base              | UAV base/landing-pad location                           |
| Assignment        | UAV-to-target assignment produced by planning           |

**Adding New Models:**

1. Create `server/schemas/database/newModel.model.js`
2. Register in `server/schemas/database/index.js`
3. Create business logic in `server/models/newModel.js`

### Mission incidents and data freshness

- `models/mission/missionIncidents.js` (test `test/mission/test-mission-incidents.js`): what goes wrong with a
  task in flight becomes `mission_incident` Events (`attributes`: `action: 'MissionIncident'`, `code`, `state`
  `raised`/`cleared`, `severity`, `taskId`, `taskKey`, `currentWp`, `totalWp`, `message`). Only transitions,
  debounced both ways (`INCIDENT_RAISE_MS`/`INCIDENT_CLEAR_MS`, per code `INCIDENT_DEBOUNCE` JSON). Fed by
  `missionWpTracking` (which also starts and ends each task's entry). An attribute the vehicle does not report,
  or no telemetry, never clears one. `listOpen(missionId)` gives the open ones. In memory: after a restart a
  `raised` Event has no `cleared`.
- `NO_PROGRESS` / `OBSTACLE_BLOCKED`: `INCIDENT_NO_PROGRESS_MS` (30 s, `0` = off), `INCIDENT_PROGRESS_MIN_M`
  (2), `INCIDENT_OBSTACLE_M` (3). Waypoint `stay` and pauses are not stalls. What the GCS ordered
  (`controlState`) reaches it through `missionWpTracking` (`setControl`): an aborted vehicle that returns, lands or
  disarms raises nothing, a failsafe or a lost link still do.
- Telemetry `failsafe` turning true on a device with no tracked task is a `warning` Event (`Failsafe`).
- An event with a `deviceId` and no `missionId` takes the mission of the task the device is flying.
- Positions: `receivedAt` (server ms of the last telemetry, `null` = none this session), `ageMs` (only in
  `GET /positions`), `attributes.batteryAt`. `attributes.obstacle_info` / `obstacleAt`
  (`[down, front, right, back, left, up]`): `null` = no data (never reported, `<side>_health: 0`, or older than
  `OBSTACLE_STALE_MS`, 10 s), `100` = nothing in range.

### State Management

**Server-side State:**

- Device registry: SQLite database with periodic health checks (30s timeout for OFFLINE status)
- Mission tracking: one XState actor per TASK (`models/mission/missionSM.js` spawns one `missionExecutionSM.js` machine per `taskId`, keyed in `listSM`), dispatched by `taskDispatcher` — see Mission Planning System
- Position updates: In-memory cache with EventBus broadcast

**Redux Data Flow:**

```
WebSocket → SocketController.onmessage → dispatch(action) →
Reducer updates state → useSelector triggers re-render
```

### Mission Planning System (task-dependency graph)

A mission is a DAG of **tasks**. Each task runs on ONE device, as waypoints, once the
tasks it depends on have completed (e.g. USV navigates → UAV takes off and surveys →
USV navigates back). `models/mission/taskGraph.js` is the SSOT for the format and its
validation (pure functions, tested in `test/mission/test-task-graph.js`).

> Naming: "task" means a node of this graph. What the external system (ExtApp) or the
> planning UI sends to ask for a mission is a **mission request** (`MissionRequest`,
> `POST /missions/requests`) — it used to be called "task".

**Mission format v4** (what planners/the editor send and what is stored in `MissionPlan`):

```javascript
{
  version: '4',
  name, description, global_origin,   // mission-level, unchanged
  tasks: [{
    task_id: 'T1',            // unique within the mission; what depends_on refers to
    device: 'usv_1',          // device name (was route.uav)
    action: 'NAVIGATE',       // SEMANTIC only (UI, logs, LLM): every task flies as wp[] + configure_mission
    depends_on: ['T0'],       // task_ids; satisfied when they reach COMPLETED (last waypoint)
    params: {                 // was route.attributes; values + ranges from config/devices/mission_schema.yaml (SSOT, which calls them `params`)
      max_vel: number,        // m/s
      idle_vel: number,       // m/s
      mode_yaw: 0-5,          // HEADING_MODE_* (0=Auto,1=Fixed,2=RC,3=Waypoint custom,4=POI,5=Gimbal yaw)
      mode_gimbal: 0-1,       // GIMBAL_MODE_* (0=Free,1=Waypoint)
      mode_trace: 0-3,        // FLIGHT_PATH_MODE_* (0=Curve,1=Curve+stop,2=Straight+stop,3=Coordinate turn)
      mode_landing: 0-4       // MISSION_FINISHED_* (0=No action,1=Home,2=Land,3=First WP,4=Infinite)
    },
    uav_type, name,           // optional
    wait_for: { battery: 80, auto_takeoff: false }, // optional, opt-in % wait for a later flight after a battery change
                              // (legacy `min_battery` still accepted). The dispatcher HOLDS the task (MissionTask.minBattery)
                              // and then needs "Continue", or counts down with `auto_takeoff` (needs a battery level).
                              // Normal tasks without it never queue silently and fail at the safety gate.
    altitude_ref: 'relative', // what a GEODETIC wp.pos[2] means (ALTITUDE_REF, taskGraph.js): 'relative' (absent:
                              // height over the takeoff; the editor and convertMissionXYZToLatLong, whose
                              // origin has alt 0) | 'amsl' (nothing produces it today). A typo is a 400
    wp: [{
      type: string,           // "takeoff" | "inspection" | ... — first wp is usually "takeoff"
      pos: [x, y, z],         // LOCAL ENU meters, NOT lat/lon — z is altitude AGL
      yaw: -180 to 180,       // 0=North, 90=East, -90=West (optional)
      gimbal: number,         // Pitch angle in degrees (optional)
      speed: number,          // m/s of the leg ARRIVING here (optional; see below)
      notes: string,          // human-readable waypoint label (optional)
      action: {}              // Custom per-waypoint actions (optional)
      target_id: string,      // element this waypoint inspects or overflies (optional; a number is stored as a string)
      tag: string             // planner's own label (optional), kept as is
    }]
  }]
}
```

- **Coverage: what was really done** (`missionCoverage.js`, `GET /missions/:id/coverage`, computed on read, never
  persisted: photos arrive after landing). Per waypoint `captured` | `visited` | `pending` | `unknown`, per `target_id`
  `done` | `partial` | `pending` | `unknown`, per task `pending[]` / `unproven[]` indexes. Index < `currentWp` is only
  `visited`; one that asks for a capture (`photo`, or inside a `video_start`…`video_stop`) is `captured` only when a
  downloaded image can be of no other waypoint: by EXIF position within the acceptance radius (altitude not compared),
  else by EXIF time (GPS time, or camera time WITH offset) against `MissionTask.wpReachedAt` (null for waypoints a
  jump went over). Photos of a device are matched across all its tasks of the mission, and a file outside the mission's
  own folder (`specific`) counts only if its time falls in the flight. No camera feedback exists on any vehicle: without
  file download (`evidenceChannel: null`, MAVLink) captures stay `visited`. `unknown`: the task ended as complete but
  the GCS did not see that waypoint reached. `target_id` never reaches the vehicle encoders. The builtin planner sets
  it (the request item's `target_id`, else `g<group>-p<point>`, `g<group>` for an area); Smart-Flies does not say which
  target a waypoint is for, so it is absent. A relief mission links back with `Mission.parentMissionId` /
  `relation: 'relief'`, and its coverage adds what the relief flew.
- **`params.mode_speed` is the ONE switch of per-waypoint speed**, stored in the mission: 1 (`SPEED_MODE_WAYPOINT`)
  flies each `wp.speed`; 0 (`SPEED_MODE_IDLE`) **and absent** (the catalog default) fly the whole route at `idle_vel`,
  every `wp.speed` ignored. `max_vel` stays the ceiling in both (validation, and DJI V2's `max_flight_speed`). Every
  profile whose waypoints carry `speed` lists it (`v2`, `mavlink`, `psdk`), with those two options. It is not a firmware
  number: each encoder translates it (DJI's inverted `use_local_cruise_vel`, PX4's `DO_CHANGE_SPEED` items). The ONE
  reader is `usesWaypointSpeed(params)` / `SPEED_MODE` (`missionSymbols.js`): the three encoders, the 4D separation
  check and `signalTimeEstimate` ask it; the client mirrors it (`SPEED_MODE`, `usesWpSpeed` in `speedProfile.js`,
  guarded by `test-speed-profile-client.js`). A planner that writes `wp.speed` must send `mode_speed: 1` (the builtin
  and Smart-Flies do). **History (2026-12-23):** the old 1 (`SPEED_MODE_IDLE_AND_MAX`, the same as 0 in every encoder)
  was removed and WAYPOINT moved from 2 to 1, with no conversion: no stored mission used `mode_speed`, and a 2 now is
  an unknown option the validator refuses. Never give 2 a new meaning.
- **`wp[i].speed` is the speed of the leg `wp[i-1] → wp[i]`**, the one arriving there. A waypoint without it flies
  that leg at `params.idle_vel`; it never carries over to later legs (`mission_schema.yaml`, the client's
  `effectiveWpSpeed`, the 4D separation check and `signalTimeEstimate`, whose base is `idle_vel`, then `max_vel`).
  `missionValidator` refuses `idle_vel` or a `wp.speed` above the route's `max_vel` or the device model's `speeds.max`
  (the latter through `missionRestrictionOf`, which lowers the `max` of those params), and WARNS that `wp.speed` is
  ignored when `mode_speed` is not 1 (`enabled_when`). ⚠ The DJI encoders (PSDK, ROS1 ConfigMission) are
  ASSUMED to follow this rule, not verified on hardware. DJI's `use_local_cruise_vel` is inverted: 0 = use the
  waypoint's own `auto_flight_speed`, 1 = fly the mission's (PSDK `dji_waypoint_v2_type.h`, the OSDK header and our
  ROS1 M300 node agree); the PSDK encoder writes 0 for a speed that differs from `idle_vel`, 1 otherwise (it used to
  be the other way round). MAVLink's DO_CHANGE_SPEED is sticky on the vehicle, so
  `missionEncodeMavlink.js` tracks the speed it holds and emits one back to `idle_vel` before a waypoint without
  `speed` that follows one with it (no `idle_vel`: nothing to go back to, the speed carries over).
- **Legacy `route[]` is still accepted everywhere** through `normalizeMission`: route *i*
  becomes task `T{i+1}` with no dependencies, `attributes` → `params`, `uav` → `device`,
  action `ROUTE`. The task_id comes from the array index, not `route.id` (planners emit
  duplicate ids). The planners (`mip_planner`, `planner.md`/MCP `MissionSchemaXYZ`) still
  emit `route[]`, so **the automatic flow gets no dependencies until they emit `tasks[]`**.
- A task carrying `attributes` but no `params` is rejected: it would silently fly on defaults.
- `validateTaskGraph` rejects: duplicate/missing ids, unknown or self dependencies, cycles,
  and **two tasks of the same device not ordered by the graph**. That last rule is the
  invariant the whole execution relies on: **a device has at most one active task**, which
  is what lets device-only ROS signals resolve to a task. Errors are returned all at once;
  over HTTP they are a `400 { error, errors }`.

**Request → plan → mission.** What was asked, how to do it and each execution are
three rows, linked `Mission.planId` → `MissionPlan.requestId` → `MissionRequest`; a mission never copies the other two.
In `models/mission/`, one file each: `missionRequest.js` (the rows of requests), `missionPlan.js` (store, check and show
plans), `mission.js` (launch and follow missions and their tasks); `requestPlanning.js` is the road between them
(request → planner → `onPlan` → launch). `mission.js` never imports `requestPlanning.js`.
A plan is never edited (a changed one is another row), so a mission always points at exactly what it flew.
`REQUEST_STATUS`: `planning` → `planned`, or `refused` (never reached a planner) / `error` (the planner failed, or its
plan cannot be flown). **A request with no plan creates no mission**: its reason is in the row (`GET /missions/requests`,
`/requests/:id`) and in an `error` event, which is how the operator finds out. A re-send with the same `externalId` is
ignored while its request is being planned or its mission is alive; after that it is a new attempt.
**Who asked** is `requestedBy` (`REQUESTED_BY`: `external` | `operator` | `agent`; the body of `POST /missions/requests`
says it, absent = `external`, unknown = 400). The id cannot tell: the planning page and the MCP send one too. Only
the mission launched by an `external` request is told to ExtApp (`requestNotices.js`): `start`, ONE `result` (code 0)
when the mission closes as `finish` / `finish_errors`, and `media`. Not a manual mission, nor that plan flown again
by hand. Notices go through one queue, in order and awaited by nobody: an ExtApp that is down (10 s timeout) is
logged and never holds a flight. A mission that ends `error` / `cancelled` tells nothing (see `TODO.md`).
`common/migrations/missionModel.js` converts an old database (one `Mission` row with everything) at startup, once:
missions, plans, tasks and photos keep their ids and links, and what was never written is worked out (`objective` from
the `case` and settings, `planner` = `smart-flies` before planners.yaml). A mission that never had a plan is left as a
request only. It runs AFTER `sync()`: it needs the new table. `objective` null = could not be known.

**Persistence:** `Mission` (1) → `MissionTask` (N, `taskKey` unique per mission, `dependsOn`,
`action`, `status`, `currentWp`/`totalWp`) → `File.taskId`. `MissionPlan.missionData` is
stored as received (`route[]` tagged `'3'`, `tasks[]` `'4'`), and `missionPlanModel.create` rejects
an invalid graph on every path, `POST /missions/plans` included; server code always reads it
through `normalizeMission`. `POST /missions/convert/xyz-to-geodetic` converts the `wp` of
`tasks[]` or `route[]` and keeps every other field. The schema migration (`MissionRoute`→`MissionTask`,
`File.routeId`→`taskId`, `Mission.task`→`request`) lives in
`common/migrations/missionTaskGraph.js` and runs at startup **before** `sequelize.sync()` —
otherwise sync creates an empty `MissionTask` next to the old table and the rename can
never happen. It is idempotent and uses SQLite's native `RENAME COLUMN` (Sequelize's
SQLite `renameColumn` rebuilds the table and can drop FK `REFERENCES`).

**Task status** (`TASK_STATUS`, `config/status.js`): `init` (waiting for dependencies) →
`loaded` → `commanded` → `running` → `complete` (last waypoint: satisfies dependents) →
`end` (closed, files handled); plus `cancelled`, `error`, and `skipped` (never ran: a
dependency failed). Sets: `TASK_ACTIVE_STATUS` (holds its device), `TASK_TERMINAL_STATUS`,
`TASK_FAILED_STATUS`. `skipped` ≠ `error`: a skipped task never flew, collapsing them
loses why the mission degraded. A mission closes when every task is terminal: `finish`, `finish_errors`
(some failed/skipped) or `error` (none completed). Only an **alive** mission is closed
automatically, so a mission already `cancelled`/`error` keeps its status and message.

Coordinates are XYZ local ENU end-to-end through planning (see `mip_planner/CLAUDE.md`
and `models/mission/coordinateConverter.js`). Conversion to/from geodetic
(`convertMissionXYZToLatLong`, `geodeticToENU`/`ENUToGeodetic`) happens only at the
edges — when talking to ROS/PX4 (`missionEncodeConfig.js` maps `pos[0..2]` straight
to `latitude/longitude/altitude` fields expected by the firmware bridge, so double-check
which coordinate frame a given consumer expects) or when rendering on the geo map.

**Mission Execution Flow:**

**`missionModel._launch` is the ONE way a plan becomes a mission**, behind two doors that run the preflight first:
`loadPlan` (loads and waits for the command) and `checkPlan` + `launchChecked` (takes off at once: launch now, a
schedule, a request; both inside ONE `oneAtATime` job, so nothing takes a device in between). Each call is a new mission
of the same stored plan, validated again (`missionPlanModel.assertFlyable`: graph, validator, at least one known device;
it throws a 400 with nothing created). `awaitCommand` is the only difference between the flows: `true` (the default, so
nothing takes off by omission) loads the roots and waits in `init` for `commandMissionManual`; `false` starts on its own
through the dispatcher, which always checks the battery (`allowLowBattery` only covers the roots a load sends itself). A
failure once the mission exists marks it `error` and is thrown as `MissionLaunchError` (with its `missionId`).

Both flows create **every** task (`init`) first and then let the dispatcher send them out.
Order matters: marking a task `error` skips its dependents, so they must already exist.
A task whose device doesn't exist is still created (`deviceId` null) and then failed, so
its dependents are skipped instead of waiting forever.

- **Automatic** (ExtApp → `POST /missions/requests` → planner → `requestPlanningModel.onPlan`): an invalid plan fails
  the request, no `MissionPlan` nor `Mission` left behind. A flyable one is stored and shown (`missionPlan`), and takes
  off on its own ONLY if `ALLOW_LAUNCH_AUTOMATIC_MISSION` is on, the preflight has no error and nothing was left
  unverified (`unverifiedOf`: terrain or separation NOT checked, `position_unknown`); else it waits in an approval row
  (below). ExtApp's `start` and the `initMission` event go out only at takeoff (`announceTakeoff`).
  **What the planner warned about** is kept in `MissionPlan.warnings` (string[]) and raises ONE `warning` event
  (`PlannerWarnings`, `announcePlannerWarnings`: the first 3 and how many more); a replan too. `plannerProblems(plan)`
  gives them the validator's shape with `code: 'planner'`: they are in `checkPlan`'s `problems`, a load's `warnings` and a
  schedule row's `problems` from the moment the plan arrives. They only inform: `unverifiedOf` skips that code, so a
  planner's wording never holds a takeoff back. A preview stores nothing, so a plan loaded from it has none.
- **Launch now** (`POST /missions/plans/:id/launch`, body `{ name?, replaceLoaded? }`): preflight, then it takes off,
  `{ missionId, planId, warnings }`. With `scheduledAt` in the body nothing is launched (schedules, below). A body that is
  not JSON, or scheduling keys without a date, are a 400: they must never be read as "now".
- **Manual** (editor → `POST /missions/plans` if the plan is new or edited, `POST /missions/plans/:id/load`, then
  `POST /missions/:id/command`). Only a STORED plan is loaded (there is no `POST /missions/load` nor `/command` any
  more). `load` (`missionModel.loadPlan`, body `{ replaceLoaded? }`, `?allowLowBattery=true`) runs the preflight and
  loads only the **roots** (no `depends_on`); a root that fails to load goes to `error`. `command` runs the preflight
  again, sets the mission `running`, commands the `loaded` roots, attaches a state machine already in
  `RunningMission` to each (`AttachRunning`, so manual roots also download files and free their device) and hands
  over to the dispatcher.
- **A loaded mission waits** (`init`) until it is commanded, `POST /missions/:id/cancel`led, or past
  `Mission.expiresAt` (`MISSION_WAIT_TTL_MS`; `missionScheduler.js`, started from `server.js`, cancels it and its open
  tasks and raises a `warning` event 5 min before, once per deadline). `POST /missions/:id/extend` gives it a new
  whole wait. `command`, `cancel` and `extend` on a mission that is not `init` (or past its deadline) are a 409
  `{ error, code: 'NOT_WAITING' }`; an unknown id is a 404. Load, command, cancel and expiry run **one at a time**
  (`oneAtATime` in `mission.js`, single process) and leave `init` through a conditional UPDATE (`_updateWaiting`):
  a mission is never both cancelled and commanded. Test: `test-mission-waiting.js`. `cancel` also takes a `running`
  mission with nothing in flight but `init` tasks (blocked or waiting): they are `skipped`, with the dispatcher held
  (`taskDispatcher.exclusive`); with a task or a state machine in flight it stays 409.
- **Schedules and approvals** (table `MissionSchedule`; rows and transitions in `missionSchedule.js`, clock and operator
  actions in `missionScheduler.js`; test `test-mission-schedule.js`). Status: `planning` → `scheduled` →
  `awaiting_confirmation` → `confirmed` → `launching` → `launched`, or `missed` / `cancelled` / `error`. Every change
  goes out on the WS as `{ scheduleUpdated: row }`. `trigger`: `automatic` (from a request) | `scheduled` (a person
  scheduled a plan).
  - **Scheduled takeoff** (`scheduledAt` set): at `scheduledAt - SCHEDULE_NOTICE_MS` the operator is told and it waits for
    confirmation; with `autoLaunch` it is `confirmed` by itself. It never flies before its date. A `confirmed` one is
    preflighted every tick (errors kept in `problems`); past `scheduledAt + toleranceS` it is `missed`. One confirmed
    BEFORE its hour also waits while a device's position is unknown (a server just restarted).
  - **`confirmedAt` is set only by a person.** A `confirmed` row without it must still meet, at takeoff, everything
    `autoLaunch` asks (`needsPerson`: the setting on, nothing unverified, no failed replan); else it waits again.
  - **Replan** (`replan`, needs a request): planned again at `scheduledAt - notice - planner timeoutS`
    (`replannedAt`, once per date); the NEW plan is what gets confirmed. Failed (`replanFailed`): confirming flies the
    previous plan, never on its own; only a new date or plan forgets it. Only the newest replan counts, and a plan that
    arrives after the row was cancelled, edited or missed is ignored.
  - **Request with a date** (`scheduledAt`, `toleranceS?`, `autoLaunch?`, `replan?`): answers
    `{ requestId, scheduleId }`; the row is `planning` until the plan arrives. The planner gets the assigned devices
    even offline or busy, without battery. A first plan is accepted after an edit, not after cancel / missed.
  - **Approval** (`scheduledAt` null): waits `MISSION_WAIT_TTL_MS` (`extend` renews, then `missed`); `confirm`
    preflights and takes off NOW, or 409 and stays. Loading or launching that plan by hand cancels the row.
  - **API** under `/missions/schedules`: `GET` (list, `GET /:id`), `PATCH /:id` (drops the confirmation),
    `POST /:id/confirm|cancel|replan|extend`. `confirm` takes `{ planId? }`: 409 `PLAN_CHANGED` if the row has another.
    `scheduledAt` is ISO 8601 with a zone and in the future, else 400 `INVALID_SCHEDULE`. A request with an open row is
    alive for the re-send check.
- **Preflight** (`models/mission/preflight.js`, test `test-preflight.js`): what the fleet of NOW says, for load,
  command and every takeoff at once (launch now, schedules, a request's plan). Every device of the graph is checked. Errors: `unknown_device`, `offline`,
  `busy` (flying, returning or in a running mission), `loaded` (another loaded mission; skipped with
  `replaceLoaded`), `battery` (roots, `batteryProblems`; skipped with the low battery confirmation, stored in
  `Mission.allowLowBattery` for the command), `far` (first waypoint of the device's FIRST task farther than
  `PREFLIGHT_MAX_DISTANCE_M` from its position). Warnings: `position_unknown`; `ground_difference` (an aerial vehicle
  with relative heights stands on ground more than 2 m higher or lower than that waypoint, by the elevation map: it
  will fly that much off the plan, and neither the terrain nor the separation check saw it); `ground_unknown`. None of
  the three takes off on its own (`unverifiedOf`); on a command `ground_difference` is an Event. A refusal is 409
  `{ error, code: 'PREFLIGHT', problems: [{ level, code, task, device, message, missionId? }] }`, code
  `LOADED_MISSION` when the only errors are `loaded`; a refused command leaves the mission waiting. The command
  ignores its own mission and the tasks that will not fly (a root that failed to load and what depends on it).
- **Availability** (`models/mission/deviceAvailability.js`, test `test-device-availability.js`): `{ free, reason:
  null|'offline'|'returning'|'mission'|'loaded'|'flying', missionId, message }`, in that order of priority. Used by
  the preflight, by `buildPlannerRequest` (only free devices reach a planner) and by the HTTP answer of
  `GET /api/devices` (`availability` on each device; NOT in the WebSocket broadcast). A task of a mission that is no
  longer `init`/`running` does not count.
- **After a restart** (`failInterruptedMissions`): requests being planned and schedule rows `planning` / `launching` go
  to `error` (never launched again by itself); EVERY alive mission, however old, goes to `error` first (so
  closing their tasks can't re-close them), then `init` tasks → `skipped`, active → `error`.
  No resume.

**Dispatcher** (`models/mission/taskDispatcher.js`, tested in `test/mission/test-task-dispatcher.js`):
- Event-driven: `TASK_UPDATED` (any task reaching a terminal status) and the internal
  `TASK_DEVICE_RELEASED` (a task's state machine reached `END`).
- A task is dispatched when its mission is `running` (the gate that keeps manual missions
  still until commanded), every `depends_on` is `complete`/`end`, **and its device is free**:
  no state machine in flight and no other `loaded`/`commanded`/`running` task in ANY
  mission. Dependencies are satisfied at the last waypoint, but the device may still be
  running its end-of-mission action (RTL/land) until its machine ends — this is what stops
  two consecutive tasks of one device from overlapping.
- **A task with `minBattery` waits for it** (a planner splits a route that does not fit one battery into flights
  T1 → T2 of the same device): ready and with its device free, it is NOT dispatched while the device reports less.
  Without it the next flight took off with whatever the first one left (above the takeoff minimum) or was refused and
  skipped its downstream. No battery reading never holds it (fail-open, like `batteryProblems`).
- **Enough battery never makes it take off by itself** (someone may be next to the drone changing it). The task stays
  `init` with `MissionTask.waitState` (`TAKEOFF_WAIT`, `config/status.js`): `battery` → `device` (offline, busy, armed
  or in the air, no home on an interface that declares `home_position`, or still being checked: it must look fit for
  `TAKEOFF_STABLE_MS`) → `ready`, or `countdown` with `takeoffAt` (`TAKEOFF_COUNTDOWN_MS`, 60 s) when `autoTakeoff`.
  A problem during the offer or the countdown goes back to `battery`/`device` with the reason in `errorMessage`. The
  countdown lives in the server; `_waits` (memory) says whom to look at again, on `POSITION_UPDATED` and on a 500 ms
  tick that runs only while something is held. The operator: `POST /missions/tasks/:id/takeoff` ("Continue", from
  `ready` or `countdown`), `/pause-countdown` (turns `autoTakeoff` off, also for later battery changes) and `/cancel`
  (the task `cancelled`, its downstream skipped); 409 `TAKEOFF_REFUSED` when it does not apply. No MCP tool: the LLM
  cannot confirm. Each wait, offer and countdown raises a `warning` event. A ROOT task is held only if it was short
  when its turn came (the launch was already the operator's yes), and never with `allowLowBattery`.
- **A refused takeoff of a task with `minBattery`** (the load worked, the command did not: arming) does not fail it:
  back to `ready` with `Takeoff refused: <reason>` and `autoTakeoff` off. Test: `test-takeoff-refused.js`.
- A failed/cancelled/skipped task skips its whole downstream (transitively, `init` only).
- **A device event contains, it does not re-plan.** On `EVENT_CREATED` of type `connection_lost` or `battery_low`
  (`_onDeviceEvent`), the task the device flies (`missionSMModel.holdDeviceTask`: the actor in `RunningMission`) closes
  as ERROR with the reason. Its dependents are NOT skipped but BLOCKED: they stay in `init`
  with the reason in `errorMessage` (`Blocked: …`), and since a dependency is not done they are never dispatched. The
  mission stays `running` until someone cancels it (which skips them). Tasks of other devices are not touched. The set of
  contained tasks is in memory (a restart fails every alive mission anyway). A vehicle still in the air stays held
  (machine `Containing`/`Contained`, device busy) until `missionLanding` sees it down. A flying one is told nothing
  (failsafe or the rest of its route are its business). A hovering one (paused or stopped) with `battery_low` is ordered
  home (`missionControl.sendHome`; `ReturnHome` only, else a warning asks for a person); without link nothing is sent.
- **`on_failure`** (mission, or task over it): `continue` | `abort_all` | `ask` (default) | `reassign`
  (`missionFailure.js`). It fires when a launched task goes to `error` in a `running` mission: not for an operator's
  abort/cancel, a skipped task or a restart, and once per task (`MissionDecision.taskId` is unique). `ask` expires into
  `continue` (`FAILURE_ASK_TIMEOUT_MS`); `reassign` only prepares a relief and never expires. A pending decision does
  not keep the mission open (every answer also works on a closed one). First answer wins, then 409. API:
  `GET /missions/decisions[/:id]`, `POST /missions/decisions/:id {choice}`; WS `missionDecision`.
- **Relief** (`missionRelief.js` + `reliefRoute.js`, tests `test-mission-failure.js`, `test-relief-route.js`):
  `POST /missions/tasks/:id/relief/proposal {deviceId?, includeUnproven?}` stores a NEW plan with what is left (plus the
  dependents it blocked); `…/relief/launch {planId, confirmFailedUnknown?}` flies exactly that one, after preflight and
  separation against what is still in the air (heights over the ground of each takeoff; horizontal only when one is not
  known), as a mission with `relation: 'relief'`. Without `deviceId` it takes the
  nearest eligible one, never the one that failed (a person may still pick it, with a warning). Moved tasks are `skipped` in the
  parent, whose coverage adds what the relief flew (`plan.relief.tasks` maps waypoints back).
- Every read-decide-dispatch runs in a **per-mission serialized queue**: that, not a DB
  claim, is what prevents a child from being dispatched twice when two parents complete
  together. Single-process assumption.

**State machines** (`missionSM.js` registry + `missionExecutionSM.js` definition):
- **One actor per task**, keyed by `taskId` in `listSM`. Creating an actor immediately
  sends `configure_mission` to the device, so only the dispatcher and the flows create them.
- The device is loaded with a **one-task mission** (`missionForTask`, dependencies
  stripped). The `LoadMission` encoder (`missionTaskForDevice`, `models/commands/commandRegistry.js`) accepts any mission shape (incl. a bare
  `route[]`) and loads the device's single task; a payload with
  several tasks for that device is rejected rather than guessed.
- ROS end-of-mission signals carry only the device: `deviceFinishedMission` /
  `deviceSyncedFiles` resolve them through the actor in `RunningMission` /
  `UAVDownloadFiles`, **not the DB** — wpTracking may already have marked the task `complete`.
- A load/command failure (`resetUAV`) marks the task `error` with the reason; left in
  `init` it would be re-dispatched forever. The one exception is a refused takeoff after a battery wait (Dispatcher).
- **Files are downloaded once per device**, by its last open task: `DecideDownload` asks
  `shouldDownloadFiles` when the task *finishes* (not when dispatched), so if a later task
  of the device got skipped meanwhile, this one downloads. Earlier tasks go through
  `FinishWithoutDownload`. The download window is the mission's `initTime` → now. A device whose
  category offers no `CameraFileDownload` (MAVLink, `sjtu`…) never downloads: without that rule its
  machine waited in `UAVDownloadFiles` for a `downloadFilesGCS` that never comes (no `onDone`) and the
  dispatcher kept the device busy until a restart. A download that is refused, aborts or does not answer in
  `FILE_DOWNLOAD_TIMEOUT_MS` goes to `DownloadFailed`: the task ends well (`end`) without files, with a `warning` event.
  `goal_sent` (a ROS 2 action) is an accepted download, not a failure.
- **A device is released when it lands, whether it says so or not** (`missionLanding.js`, test
  `test-mission-release-device.js`): last waypoint reached + seen ARMED during the task + `DISARMED` for 5 s closes the
  task as the vehicle's own signal would. The PX4 offboard node never calls `/GCS/GCSCommand`: its device stayed busy
  until a restart. The 5 s let that signal go first (a late one could close the device's NEXT task); "seen ARMED"
  because waypoints are reached whatever the height, so a task over its base is `complete` before it takes off. A
  vehicle that hovers at the end stays busy until it is down. The same watch closes a task whose vehicle flew and
  disarmed BEFORE its last waypoint: `error` ("landed before finishing its route"), or `cancelled` when aborted.
- **Pause, resume, abort** (`missionControl.js`, test `test-mission-control.js`):
  `POST /missions/tasks/:id/pause|resume|abort` and `POST /missions/:id/pause|resume|abort` (a mission still `init` is
  cancelled, not aborted). What was ORDERED is `controlState` (`pausing`|`paused`|`resuming`|`aborting`) +
  `controlMessage`, on the task and the mission, never a `status`. Answers carry one
  `{ taskId, deviceId, result: confirmed|unconfirmed|refused|unsupported, message }` per device.
  - The command is what the device offers: pause = `PauseMission`, else `Hold`; resume = `ResumeMission` only (PX4 over
    ROS 2 has none: `resumable: false`); abort = `ReturnHome`, else `StopMission` (`stopped_no_return`, hovering).
  - `confirmed` needs telemetry received AFTER the order (`EVENTS.TELEMETRY_PATCH`), never the ACK alone: pause =
    `missionExecState PAUSED` / `flightMode HOLD` (a sustained stop only for a device that reports neither); abort =
    RTL/LAND/landing. `CONTROL_CONFIRM_TIMEOUT_MS`, `CONTROL_STILL_MS`.
  - While a mission has a `controlState` the dispatcher launches nothing (countdowns restart), and
    `missionModel.holdLaunch` stops a task between its load and its takeoff command.
  - An aborted task stays active (machine in `return2home`, device busy, no waypoint progress) until it is down and
    disarmed; then it is `cancelled`. Mission abort: Hold everybody, then one `ReturnHome` every
    `ABORT_RETURN_INTERVAL_MS`, nearest to home first; the mission ends `cancelled`.
  - Pause warns and resume refuses (409 `RESUME_REFUSED`) on separation: horizontal only, a stopped device against
    what the others have left to fly (10 m). Resume also asks for online, fresh telemetry, armed, battery.
  - A pause or resume from the RC is followed from telemetry. A restart leaves no `controlState`.
- **Obstacle assistance** (`obstacleAssist.js`; pure checks `obstacleManoeuvres.js`, geometry and frames
  `obstacleGeometry.js`; tests `test-obstacle-*.js`): `GET /missions/tasks/:id/obstacle-context` and
  `POST .../obstacle-manoeuvre` `{ manoeuvreId, resume? }`. Nobody pilots: `wait`, `climb`, `sidestep_left|right`,
  `abort` (`skip_waypoint` is always refused: no command for it). Env `MANOEUVRE_*` (`config.js`).
  - Only for a task with an `OBSTACLE_BLOCKED` block at its current waypoint. A move needs an armed multirotor in the
    air, stopped, with fresh telemetry and a fresh sensor on that side. Never backwards nor down.
  - 409 `PROPOSAL_UNKNOWN` | `PROPOSAL_EXPIRED` | `REFUSED` | `EXHAUSTED` | `BUSY` | `CHANGED`. A move holds the
    task first (`controlState: paused`), sends one `MoveRelative`, confirms by telemetry and holds it on a silent
    sensor or timeout. Operator orders cancel it (`missionControl.orderListeners`) and are sent after it
    (`busyDevices`).
  - **PX4 over ROS 2 cannot resume after it** (no resume command; `DO_REPOSITION` leaves offboard). The autopilot flies
    the move: an avoidance that runs in the offboard program does not act during it. Not tried in SITL.
  - Attempts per block are in memory. When they run out, `on_failure` (`missionFailure.onBlocked`): `abort_all` aborts,
    any other policy leaves it hovering for a person. Once that task is aborted, a relief can fly the rest.
  - Slot `planned_trajectory` (`nav_msgs/Path`, capability `onboard_trajectory`): no interface declares it yet.
- Full XState definition: states `LoadMission`, `Commadmission`, `RunningMission`,
  `DecideDownload`, `UAVDownloadFiles`, `DownloadFailed`, `FinishWithoutDownload`, `DownloadFilesGCS`,
  `resetUAV`, `return2home`, `stopMission`, `END` — not a simple linear pipeline.

**Endpoints:** `GET /missions/tasks` (tasks, filters `id`/`missionId`/`deviceId`/`status`),
`POST /missions/tasks/:id/takeoff|pause-countdown|cancel` (a held takeoff, above),
`POST /missions/requests`, `/plans`, `/plans/:id/load`, `/:id/command`, `/:id/cancel`, `/:id/extend`, and `/show` / `/showXYZ`, which only draw a plan in the editor of every
client (nothing stored, loaded or flown; there is no `POST /missions`). Deprecated alias of `/requests` kept for the
external system: `POST /missions/sendTask` (ExtApp) — remove it once ExtApp migrates.

**Known gaps:** planners still emit `route[]` (no dependencies in the automatic flow);
the UAV-to-UAV separation check (4D: space + time, `findInterRouteCollisions` in
`models/collision/collisionDetector.js`, called "inter-route": two segments of different UAVs closer than
`SPATIAL_THRESHOLD` 10 m whose estimated times differ by ≤ `TIME_WINDOW` 10 s) runs behind
`POST /missions/validate` and `/resolve` AND, as an ERROR that blocks, inside `missionValidator` (so on every launch,
`POST /missions/check` and preview: see "Mission safety" below). `/validate` returns the conflicts structured in `interRouteCollisions`
(`[{ routeA, routeB: { id (task_id), name, uav, segmentIndex, hold? }, point, distance, timeA, timeB, timeDiff }]`,
`[]` when none; with `collision_objects: []` only the UAV separation can fail; test
`test/mission/test-validate-collisions-api.js`). It reads `tasks[]` (through `normalizeMission`, via `missionLegs`) and the legacy `route[]`:
a task starts when the latest of its `depends_on` ends (a legacy route has none: t=0), each leg is flown at the
`speed` of the waypoint it arrives at (else `idle_vel`, then `max_vel`, then 5 m/s), and each waypoint adds
its dwell time (`action.stay` always, plus `INSPECTION_DWELL` 3 s, a guess, at EVERY waypoint when the task's
`params.mode_trace` is 1 or 2, the "+stop" modes; with 0, 3 or none a photo/gimbal adds nothing). A UAV stopped at a waypoint counts as a still piece over its whole
`[arrive, depart]` interval (conflict `hold: true`: against another UAV's leg or stop within `SPATIAL_THRESHOLD` and
`TIME_WINDOW`). Between two MOVING legs the time is compared only at each segment pair's closest approach (see `TODO.md` › Colisiones respetando el grafo de
tareas). `MissionTask.initTime` is created with the graph but `editTask` restamps it the first
time the task is `commanded` (its real start), so the report windows of two tasks on one device do not overlap; a
task that never got commanded keeps the creation time.

**Mission planners** (`models/planners/`; test `test/planners/test-planners.js`; decisions: `docs/decisions/planner-api.md`).
The planners the GCS can ask for a mission are in `config/planning/planners.yaml` (zod `schemas/zod/planner.js`,
strict; an invalid file enables NO planner and says why). `plannersRegistry` checks each one at boot
(`adapter.check()`, 3 s) and enables the ones that answer; one that is down never stops the server and is looked at
again every 30 s. `select()` gives the one a request names, else the `default: true`, else the first enabled; a NAMED
planner that is down is an error, never a silent switch (it would change the plan). Every adapter has the same
contract: `check() → {ok, reason?}`, `submit(request) → {warnings}` (throws on a refusal), `poll(id) → {status:
'running'|'done'|'failed', plan?, warnings?, error?}` (never throws; its warnings are added to `submit`'s, once each); `adapters/smartFlies.js` is the only one today and wraps
the legacy `/mission_request` + `/get_plan` (its manifest is declared in the YAML: it cannot describe itself).
`planRunner` submits, polls every 10 s and gives up after the planner's `timeoutS` (120); it calls `onResult(plan,
opts)` ONCE (`requestPlanningModel.request` passes `onPlan`, which owns what comes of it; `opts` = `{ timedOut }` or
`{ errorMessage }`, or `{ warnings }`, the planner's own, with a plan). A failure Smart-Flies writes as a string (`Planner failed: …`) fails the request at once instead
of timing out. `request` picks the planner BEFORE building the request: an unknown mission type, none
available, or none that plans it (`UNSUPPORTED`) → a `refused` request with the reason, `status: 'ERROR'`.
**The id a planner gets is never used twice and is no row id** (`nextPlanningJobId`, from the clock; previews too):
Smart-Flies keeps its plans on disk by it (`mission_<id>.yaml`) and is polled right after the submit, so a repeated id
would return, and fly, an old plan.

**What a planner plans, and what it is sent** (`models/planners/plannerSupport.js`, pure). The manifest lists the mission
`case`s it plans, each with optional `targetTypes` (the `type` of the mission types it takes for that case; one case
covers tower `object` and vegetation `point`) and `vehicleTypes` / `capabilities` that narrow `requirements` for that
case (vehicle types only narrow, capabilities add up). `select(requestedId, missionType)` keeps the planners that plan
the mission type. `requestPlanningModel.buildPlannerRequest({ missionType, planner })` sends a device only if it meets the mission type's
requirements AND the planner's (`deviceMismatch`, same `requirementMismatch`, the reason names who asked). The names
in a manifest are checked at boot (`manifestProblems`): an unknown vehicle type or capability disables the planner
with the reason, instead of leaving it with no device. The request carries `targetType` (the mission type's `type`: what a
group of `locations` is). Each device of the request carries, besides `vehicle`,
`missionProfile` = `leanMissionProfile(categoryModel.missionProfile(category, missionRestrictionOf(device)))`: the
`params`, waypoint `waypointParams` and `actions` its mission can carry, each with type and range and no UI labels.
**Contract: a plan may only use those keys, and a select value the profile offers** (`missionValidator` refuses
the rest). Smart-Flies does it (`UAV.fit_Option`: a value not offered, e.g. `mode_yaw` 2 on MAVLink, goes as the
profile default plus a warning; numbers are never changed). The mission type is looked up by its real `id`
(`planningController.getMissionType`), no longer by array position.

**API.** `GET /api/planners` lists them with `enabled`/`reason` and the manifest (never `headers`).
`POST /api/missions/requests` takes an optional `planner` (id, a string; else the default among those that plan
the type). The id is kept in `MissionRequest.planner`, not sent to the planner. `requestPlanningModel.request` returns
`{ status: 'ERROR', requestId, error: { code, message } }` for a refusal the caller can fix and the controller maps it
(`requestErrorStatus`: 400 `UNKNOWN_MISSION_TYPE` / `UNKNOWN`, 422 `UNSUPPORTED`, 503 `DISABLED` / `NO_PLANNER`);
the request is also stored `refused` with the reason. `requestErrorStatus` is a function because
`controllers/mission.js` and `models/mission/` import each other. Test: `test/planners/test-planners-api.js`.
`GET /api/planners?missionType=<id>` adds `supports` and `unsupportedReason` to each one (the picker greys it out;
the client never reimplements the manifest rules). Both `POST /missions/requests` and `/missions/preview` take an
optional `assignments` (`[{ device: { id }, base: { id, latitude, longitude }, settings }]`): the pairs the operator has
on screen, instead of the saved ones (`getBasesSettings`); the settings of an assignment win over the mission type's
defaults, and only keys the type knows get through. A `*_speed` setting above what the device may fly is limited to it
(logged). A refusal of a request without a date is answered as an error only to `requestedBy: 'operator'`; anyone else
gets `all ok` and finds it in the request's row. **`POST /missions/preview`** (`requestPlanningModel.preview`) is the
same road as a request (planner choice, candidate devices, `missionProfile`) but waits for the plan (up to the planner's
`timeoutS`) and returns `{ planner, plan, problems }` (the validator's plus the planner's own warnings, `{ level, message }`; a plan it refuses still
comes back so it can be seen): nothing is stored and nothing is sent to a device. Refusals: 400 `UNKNOWN_MISSION_TYPE`/`UNKNOWN`,
422 `UNSUPPORTED`/`NO_BASES`/`NO_DEVICES`, 502 `PLANNING_FAILED`, 503 `DISABLED`/`NO_PLANNER`, 504 `PLANNING_TIMEOUT`.
The browser never calls a planner: the GCS is the bridge.

**The built-in planner** (`protocol: builtin`, `models/planners/builtin/nearestNeighbor.js` + `adapters/builtin.js`;
test `test/planners/test-builtin-planner.js`). Inside the GCS, so it never needs a process: no `url`, and its manifest is
`BUILTIN_MANIFEST` in code (the file cannot declare it). It plans vegetation (`case 1`, `point`, camera) and overfly
(`case 4`: mission types 4 `object`, 5 `path`, 6 `area` of `config.yaml`) with `planNearestNeighbor(request) → { tasks,
warnings }`, pure: the drone that has flown the least takes the nearest block (every group of `locations` is a block, never
split), then `twoOpt.js` improves each drone's order (return to base included; a block is reversed at most). With
`targetType: 'area'` a group is an outline (first vertex repeated or not) and `areaSweep.js` turns it into parallel passes at
most `pass_spacing` apart, one block, so ONE drone per area; a concave outline is swept in pieces, and a hop that leaves it is
a warning. A self-crossing outline, or one that needs more points than the limit, is refused. One task per drone (`takeoff` → climb → targets → a `return to base` waypoint over the base at the working height; what it does there is
`mode_landing`, landing by default), and only keys of the device's `missionProfile` (an option not offered → its default, a
number → its range, each one a warning). A flight that does not fit the battery is a WARNING (`flightBudget.js`; it says so
when the 40 min are assumed). It does not avoid collisions nor share the work by energy; it takes at most `MAX_TARGETS`
(500 points flown; ~0.2 s at worst). It plans inside `submit` and `poll` hands the plan over once; `planRunner` polls
once right away so it does not wait a period. Smart-Flies takes only `object` targets for `case 1`, so vegetation
goes to the builtin and a tower never does.

**Its heights follow the terrain** (`builtin/terrainFollow.js`, `planOverTerrain`, what the adapter runs; test
`test-builtin-terrain.js`). The operator's height (`security_height`, `vertical_offset`) is over the GROUND of each target;
the mission still carries heights over the takeoff: `asked + ground there - ground at the takeoff`. Where the ground
between two waypoints leaves the leg more than a fifth of that height off (1 to 5 m), it adds waypoints
(`notes: 'follow the terrain'`, no `target_id` nor action): up and down inside a block, only up on the way to, between and
back from the blocks. Ground from `terrainProvider()` (30 s at most), sampled like the validator. No data for a drone's
waypoints = its heights as over flat ground plus a warning, never a 0. It also warns when it flies below 0 or above 120 m
over the takeoff (`px4_ros2`'s node refuses those). `planNearestNeighbor` alone is the plan over flat ground.
**Takeoff**: `device.start` (`{ latitude, longitude }`, from `buildPlannerRequest`: where the device stands now, only within
`PREFLIGHT_MAX_DISTANCE_M` of its base and never in a mission with a date), else the base. It always returns to the base.
Smart-Flies ignores `start`.

Not there yet (plan, later phases): callback + cancel (phase 5), the `v1` protocol.

**Command Execution:**

- Two channels: ROS services OR FlatBuffer commands
- 5-second timeout with automatic error callbacks
- A send that reached a firmware command endpoint (`px4_msgs/msg/VehicleCommand`, `mavlink/*_COMMAND`) answers with `commandIds`: the firmware command ids it will acknowledge, in the order sent (a PX4 Gimbal sends CONFIGURE then PITCHYAW: `[1001, 1000]`), `[]` for any other endpoint. The client matches them against the ACKs of the device to attribute one to the command it sent (`useDeviceCommands`). An ACK is an event, so the position queues them: `attributes.commandAcks`, newest first, the last `COMMAND_ACKS_KEPT` (8), each `{ seq, command, commandRaw, result, resultRaw, at }` with a `seq` that only grows (also across a restart) so the client handles each one once, even two identical ones or two inside one broadcast tick. `commandAck*` / `resultCmdAck*` keep holding the last one. A later id still closes the earlier ones of a sequence
- Gimbal axes the telemetry does not give stay unknown: `attributes.gimbal = [pitch, roll, yaw]` is null until the first sample and its yaw is null while no source reports one (never 0); `gimbalRequest` asks for any axis it cannot complete
- Command contract: `config/devices/command_schema.yaml` (same pattern as `mission_schema.yaml`) says what each command means — params with unit/min/max/default/required, label, group, `severity`, `confirm`, `hidden`. WHICH endpoint of a device implements a command, and how its message is built, is a registry like `msgDecode`'s: `models/commands/commandEncoders.js` (`register(CommandType, { key?, msgType? }, encoder)`; specific msgTypes such as `px4_msgs/msg/VehicleCommand` match by msgType, generic ones such as `std_srvs/SetBool` by the endpoint key) filled in `models/commands/commandRegistry.js`. Availability is DERIVED from the endpoints the category already declares — no per-category list. A command matching two endpoints of one category is a boot problem until `commands.<Type>.via` (e.g. `publishers.vehicle_command`) picks one; `test/fixtures/golden/category_commands.json` is the golden list per category. A category may narrow a command's params in its `commands:` block of `devices_msg.yaml` (min/max/step/default/options only, never widen). `models/commands/commandSchema.js` validates both at boot and resolves them; `GET /api/commands/types` returns each command resolved for the device, and `sendCommand` validates `attributes` against that SAME resolved command (out of range / wrong type / unknown / missing required → `{ state: 'error', msg }`, never clamped; defaults filled), so handlers and builders get clean values. `freeform: true` skips it (LoadMission and UploadMission: their payload is a mission, validated by taskGraph)
- Command types: `CommandType` in `config/commandTypes.js` (PascalCase: `LoadMission`, `CommandMission`, `CameraFileDownload`, …). Not the same thing as the endpoint key that implements it on a device (`configure_mission`, `command_mission`: keys of `devices_msg.yaml`, snake_case, enumerated by `SubscriberKey`/`ServiceKey`/`PublisherKey` in `config/deviceMsgCatalog.js`). A key names a slot, not the ROS name (that is `name:`), but it IS the MQTT topic segment (`muav/<device>/pub/<slot>`, `muav/<device>/srv/<key>`), so renaming one means updating the drone's `mqtt_client` config. The client mirrors it in `client/src/common/util/commandTypes.js`; `test/commands/test-command-types-mirror.js` fails if they drift

### ROS Integration

**Device Configuration** (`server/config/devices/interfaces/<category>.yaml`, one file per
category). A "category" is an INTERFACE — how the GCS talks to a device (message set + topics +
encoders of one software stack), not a kind of vehicle (decisions: `docs/decisions/vehicle-platforms.md`). The
name `devices_msg` survives in code and comments for this catalog (it was one `devices_msg.yaml`).

```yaml
# config/devices/interfaces/dji_M210_noetic.yaml — the file name IS the key
subscribers:
  position:
    name: '/dji_osdk_ros/gps_position'
    messageType: 'sensor_msgs/NavSatFix'
  battery:
    name: '/dji_osdk_ros/battery_state'
    messageType: 'sensor_msgs/BatteryState'
services:
  configure_mission:
    name: '/dji_control/configure_mission'
    messageType: 'aerialcore_common/ConfigMission'
```

Every `*.yaml` of the folder is an interface (no index to register it in; other extensions are
ignored, a file name that is not a key `^[A-Za-z0-9_]+$` is reported). Each one is validated by ONE
validator (`models/interfaces/interfaceCatalog.js` + the strict zod schema `schemas/zod/interface.js`)
that the boot, the API and `test/devices/test-interfaces.js` share: an unknown key (`nmae:`), a param of the
wrong type, a ROS `name` without `/` or with spaces, a missing `messageType`, a MAVLink entry with a
`name` or an interface mixing formats are errors. An invalid file is NOT loaded (`logger.error` with
all its problems; the others keep working; `LOG_LEVEL=debug` throws) and its devices hit the boot
error "category does not exist". A new param a decoder reads must be added to the schema, or every
file using it is refused. Every block names its type with `messageType`; the old
`serviceType`/`actionType` are schema errors. (`serviceType`/`actionType` survive only as the
rosbridge argument names, inside `rosServices`/`rosAction`.)

Every concrete interface says what it can drive: the `firmwares` it works with correctly
(`FIRMWARE`: dji, px4, ardupilot, nav2, custom — one for a firmware-specific bridge such as DJI
OSDK, uXRCE-DDS or a MAVLink dialect, several for one that only translates: mavros is MAVLink in
ROS, so a mavros interface lists px4 AND ardupilot) and the `vehicleTypes` it can serve
(`VEHICLE_TYPE`: multirotor, fixed_wing, vtol, flapping_wing, usv, ugv), both in `config/status.js`.
Which firmware a vehicle actually RUNS is a fact of its device model / device (plan F2), not of
the interface; `control` (autopilot |
companion) is informative, nothing branches on it. A variant is a file with `extends: <parent>`:
resolved in two passes (file order does not matter), block entries merged one by one, field by
field (`slot: null` removes an inherited one), everything else replaced. An unknown parent, a cycle
or an invalid parent leave the child out, saying why. `abstract: true` = a base only to extend: not
listed, refused for a device (`deviceProblem`). `mission:` pins the mission_schema profile when the
one derived from configure_mission is not right (it replaced the per-category list in
`missionSymbols.js`). `GET /api/category/:category` returns the RESOLVED category; the editor loads
`GET /api/category/:category/raw` (the file as written) so saving does not copy every inherited entry
into the file. `GET /api/category?details=true` → `[{name, root, firmware, vehicleTypes, control}]`,
each `root` (top of its `extends` chain) before its variants.

**Device models** (`config/devices/device_models/<key>.yaml`, `models/deviceModels/`): WHAT a vehicle
is, apart from its interface (HOW it is talked to). A device = `deviceModel` + `category`
(`Device.deviceModel`). Same conventions as the interfaces: one file per model, file name = key,
strict zod schema (`schemas/zod/deviceModel.js`), `extends` (objects merged key by key) and
`abstract` (`_dji_rotorcraft` holds what the DJI models share). A model declares `vehicleType`
(required), the **`interfaces` a device of it can use, written out** (required, may be `[]`: the
form offers exactly these, so x500 never sees `catec`, which is mavros with CATEC's own topics), the
`firmware` it runs (a list; NOT declared = not known), `label`, `icon` (client key) / `model3d` (see below), and
what a planner needs: `physics` / `battery` (field names are Smart-Flies-MUAVPlanner's, plus our `flight_time_min`:
nominal minutes on a full battery, which the planner_sandbox budgets each flight with; absent = its default, 40. `POST
/missions/convert/geodetic-to-xyz` refuses, with a 400 that NAMES each one, a device farther than 10 km from every
target (`MAX_MISSION_SPAN_M`) or one that cannot fly to its nearest target and back on the battery it reports now
(`models/mission/flightBudget.js`, the same model and constants as the sandbox's `lib/energy.py`: keep them in step;
test `test-coordinate-converter.js`). It refuses, never drops: the operator may have named that drone), `speeds`
(`max`: the operating ceiling, none of the others above it; `navigation`: transit, the reach check's speed;
`mission`: only a DEFAULT inspection speed, a request's own wins; `fixed_wing`), `limits` (`min_turn_radius`, `min_fixed_wing_altitude`), `vtol`
(`transition_airspeed`, `front_transition_duration`, `back_transition_deceleration`), `obstacle_sensor`; the
mission validator's wing geometry reads them. Every vehicle type has a `generic_<type>` model (boot
problem otherwise), listing only the GENERIC interfaces of its type. The hand-written list is checked
at boot by the compatibility rule: `model.vehicleType ∈ interface.vehicleTypes` ∧ (`model.firmware`
undeclared ∨ it meets `interface.firmwares`) (`incompatibility`, pure); a model listing an unknown or
incompatible interface is NOT loaded. A device pair is valid when the model lists the interface
(`modelInterfaceProblem`). An interface's `defaultModel` (else the generic of its first vehicle type;
it must list the interface) is what a device gets when none is given: `POST /api/devices` fills it
(MCP/ExtApp create devices without one), and at boot a device with a null `deviceModel` (the column
was added empty) gets it once (`DevicesModel.#checkDeviceModel`, logged); a stored pair that no longer
fits is a warning, never a stop. `POST`/`PUT` refuse an unknown model (400, path `['deviceModel']`) or
an interface the model does not list (path `['category']`). `GET /api/device-models[?category=]`
(grouped by vehicle type, generic last; with `category`, the models that list it, default first),
`GET /api/device-models/:model`; `GET /api/category?deviceModel=` → the interfaces that model lists
(with `details=true` each carries its `messageFormat`, which decides the protocols offered). `getAll` adds `platform: {vehicleType, label, icon,
model3d}` (the generic of its type fills a missing icon/model3d): the client draws a device by it,
never by its category name. **`model3d` is already resolved by the server** (`model3dOf`, `deviceModels.js`).
**A model with assets is a folder** (`deviceModelStore.js`, same idea as `server/config/element-types/<key>/`): `device_models/<key>/model.yaml`
+ `model.glb`. **A model that is not for the repo (a private vehicle) goes in `server/data/device-models/<key>/`**, same layout (`userDeviceModelsDir`):
`data/` is already ignored by git, so there is no rule to keep and nothing to commit by mistake, and the folder may not exist (it is the
common case). The loader reads both places, the repo's first; a key in both is reported and the repo's stays. Without that folder the model
does not exist in this installation, and a device that kept it is drawn as the generic of its type. A model with nothing else stays a flat `<key>.yaml`; a key in both forms, a folder without `model.yaml`
or a bad folder name is reported and not loaded. Files are read at boot, like the YAML. `platform.model3d` is, in order: the file in its
own folder (URL `GET /api/device-models/:model/model`, from the catalog, never from the request), else its YAML `model3d` (the KEY of another
model whose folder holds the file: `x500_aerosub` → `x500`, `dji_M600` → `dji_M210`), else the same for
its `generic_<vehicleType>` (`generic_usv` → `tug_boat_aerosub`), with no code in the client; a new robot with a model is one folder. The `generic_<type>` models are the basic types to inherit from (`extends`) and
what an unknown vehicle is drawn as. Convert a simulator model (Z up, X forward) into `model.glb` (Y up, front toward -Z, what `R3FDevices` expects):
`uv run server/scripts/rosModelToGlb.py <mesh> <out.glb>` for one mesh, `uv run server/scripts/sdfModelToGlb.py <model.sdf> <out.glb> [keep]` for a
model made of several (assembled with the SDF poses, with its colours and a double-sided matte material; it does NOT decimate unless `keep` < 1, because decimating eats thin sheets). The x500's own `model.glb` is a SIMPLIFIED rebuild with primitives (~2.4k triangles, 96 KB; PX4's full `x500_base` is 250k and 5 MB), made in Blender with the same dimensions as the full one; the full one is what `sdfModelToGlb.py` gives. `a36_aerosub` (private, in `data/`) is the example of a vessel
driven by hand that only reports `/<id>/gps/fix`: the public interface `usv_ros2_gps` (`usv_ros2` without heading, camera or mission
services, so the watchdog does not call them missing; `usv_aerosub` lists it, so the interface never depends on a private model) and `capabilities: {}`. Its device id must be `a36_ocean_infinity`
(the ROS namespace). A new interface also goes in `test/fixtures/golden/interfaces_golden.json` and `category_commands.json`. **What a planner is told** is `planningProfileOf(device)` (plan › F6):
`{ deviceModel, vehicleType, capabilities (effective), label, firmware, speeds, limits, vtol, physics, battery,
obstacle_sensor }`, a block only when the model declares it (never a default: the planner then uses its own,
as when it runs without the GCS). It goes out as `vehicle` on each device of the Smart-Flies request
(`buildPlannerRequest`) and of `POST /missions/convert/geodetic-to-xyz` (LLM planner, mip via the evaluator);
both also carry `missionProfile` per device (`leanMissionProfile`, see Mission planners: e.g. whether `speed` is an
allowed waypoint param; absent when the interface has no profile);
`category` still goes too, for planners that do not read `vehicle` yet, but it is no longer part of a
device's identity there (name + id). Which devices may fly a mission type of `config/planning/config.yaml`
is `vehicleTypes` + `capabilities` under its `data.devices` (`models/planningRequirements.js`, checked at
boot), never category names. MAVLink: the HEARTBEAT's `MAV_TYPE` (`vehicleTypeOfMavType`) is compared
with the model when a vehicle comes online; a mismatch is a warning once, never a refusal. The DJI
physics are UNVERIFIED copies of the old `devices.yaml` (TODO); `standard_vtol`'s numbers are PX4 SITL's
parameter values, each named in its file (a real airframe's may differ).

**Capabilities** (`config/devices/capabilities.yaml`, `models/capabilities/capabilityCatalog.js`): WHAT a
vehicle can do, and which COMMANDS and telemetry SLOTS implement each one (`autonomous_mission`,
`flight_control`, `navigation`, `file_download`, `gimbal`, `camera`, `camera_stream`, `rtk`, `obstacle_sensing`,
`threat_detection`, `humidity_sensor`, `lidar_2d`, `lidar_3d`); a command or slot belongs to at most one, and what none owns
(SetLocalOrigin, position, battery…) every device has. The interfaces are untouched: they declare topics, the
catalog says what each one is for. A model declares `capabilities: { name: standard | optional }` (`{}` =
telemetry only, `'*'` = everything its interface implements, the generics); a unit switches them in
`attributes.capabilities` (`{ rtk: true }` enables an optional one, `{ gimbal: false }` disables a
standard one; only the ones its model declares, `capabilityOverrideProblem`, 400; a model change drops
them). **Effective** = the model's (+ switches) that the interface IMPLEMENTS (`implementedBy`: a slot
declared, or a command `commandRegistry` resolves) — `deviceModelsModel.capabilitiesOf(device)`, null for
an unknown category (then nothing is gated). The exception is an **`onboard`** capability (`lidar_2d` on
bcr_bot, `lidar_3d` optional on x500): equipment the GCS gives no command nor mission item (a boot problem
otherwise; a slot to READ it is fine, `lidar_3d` owns `lidar_3d_points`) and counts when the model declares it,
whatever the interface (`implementedBy` skips onboard ones, so no interface "implements" a lidar); a `'*'` generic
never gets one. It matters for planning (mission type requirements, `planningProfileOf`) and, with a slot, for
watching it. Gated with `allowsCommand` / `allowsSlot`:
`/api/commands/types` and `sendCommand` (so `shouldDownloadFiles` too), ROS subscriptions (`subscribeDevice`
now takes `deviceModel` + `attributes`), the watchdog's expected slots, MAVLink stream requests and
`_ingest`, MQTT and FlatBuffer ingestion. `getAll` adds `capabilities` (sorted list). Example: griffin on
`ardupilot_mavlink` gets only SetLocalOrigin (no `flight_control`), griffin on its mavros interface gets `humidity`,
an x500 there would not. `editDevice` rebuilds the ROS subscriptions on ANY change they depend on (name,
category, model, attributes, camera), deciding on the STORED protocol (a partial PUT carries none).
MAVLink re-reads the device only when its lookup cache expires.

**Mission content follows the vehicle** (plan › F5 · Contenido de la misión). A mission may carry only what its
interface encodes ∩ what its vehicle can do. A capability may own mission items in `capabilities.yaml`
(`mission: { actions, params, waypoint_params }`: `gimbal` → action `gimbal`, `mode_gimbal`, wp `gimbal`; `camera`,
which has no command nor slot → `photo`, `video_*`, `focus_camara`, `zoom_camera`), and `implementedBy` also
counts an interface whose mission profile has one of them. What depends on the vehicle TYPE is `vehicleTypes` on
the item or option in `mission_schema.yaml` (`vtol_transition: [vtol]`). `categoryModel`'s mission getters take an
optional `restrict` (`deviceModelsModel.missionRestrictionOf(device)`: `{ vehicleType, allows(kind, key) }`;
`category.js` cannot import deviceModels, which imports it): without it what the interface encodes, with it what
that device can do. The editor's endpoints (`/api/category/actions|attributeslist|atributesparam|waypointparams|
attributesdefaults/:type`) take `?deviceId=` for it (then the device's own interface; unknown id → 404).
`models/mission/missionValidator.js` is the ONE validator: an item the device cannot carry, a select option it is
not offered, a number out of range, an unknown key → ERROR, located (`{ level, task, device, wp, field, message }`,
`formatProblem` → `T1 · wp 2 · action.gimbal: …`). It refuses every load: manual (`/missions/plans/:id/load` → 400 with
`problems`), automatic (→ request `error`) and the bare `LoadMission` command (MCP; in
`sendToDevice`). A device that does not exist is a WARNING (the task fails and skips its dependents), but a launch with
no known device at all is refused.
`POST /missions/check` returns `{ ok, problems }` without loading: the editor's Validate button. A manual load that the
validator lets through answers `{ missionId, planId, results, warnings }`, `warnings` being its non-refusing problems
(same located shape, plus the preflight's `position_unknown`; `[]` when none); the other loads (the automatic flow, the bare `LoadMission` command) do not report them.
**Geometry on the wing** (VTOL / fixed wing) is a WARNING, never a refusal: estimates from the device model's
`speeds.fixed_wing`, `limits.min_turn_radius` / `min_fixed_wing_altitude` and `vtol.*` (standard_vtol: PX4 SITL
parameter values, each named in its file). Walking the route with its `vtol_transition`s, it checks room for the
transition to the wing (airspeed × duration), each turn on the wing (R·tan(θ/2) of both legs; past 150° it needs a
loiter), braking back to the rotors (v²/2a) and the height on the wing (relative heights only). A check whose
numbers the model lacks is skipped, never guessed.

**Mission safety** (`models/mission/missionSafety.js`, called by `missionProblems`; test `test/mission/test-mission-safety.js`).
Two checks that need the WHOLE mission, so they run where it is validated (every launch of a plan,
`POST /missions/check`, preview), not on the one-task `LoadMission` command. Positions are geodetic `[lat, lng, h]`.
- **Separation between UAVs**: `findInterRouteCollisions` (see Known gaps) over the tasks, projected to a local plane.
  A conflict is an **ERROR** (the mission is not loaded): one per pair of tasks, the tightest leg pair plus how many there
  were. It follows `depends_on`, the dwell time and each leg's `wp.speed`, so tasks in sequence never conflict.
  Heights are compared OVER THE SEA: a relative one is over its own takeoff (`takeoffsOf`), so the ground there is added
  (`groundsOf`). The provider is asked only when two routes come within 10 m seen from above and did not take off from the
  same place (5 m). An unknown ground is a WARNING "UAV separation was NOT checked in height" (`unverifiedOf`: it does not
  take off on its own) and that pair is compared as if both took off at the same height. Without `options.terrain`, all
  are taken to be at the same height. `POST /missions/validate` (XYZ) still compares them so: the load is what refuses.
- **Clearance over the terrain**: every waypoint plus a point every 25 m along each leg (at most ~300 per mission, one
  request) of every AERIAL task (vehicle type multirotor / fixed wing / VTOL / flapping wing) against the ground. A
  relative height (`altitude_ref`, the default) is over the takeoff point, so the ground there is added to it; `amsl` is
  compared as is. **The takeoff is the TASK's** (`takeoffsInOrder`, the one rule of both checks, the profile and the
  relief): the first waypoint for a device's first task, then where the one before left it (`mode_landing` 1 = the same
  takeoff, 3 = its first waypoint, else its last), whatever the interface: `px4_ros2`'s node measures from each takeoff
  too. Its `home` is the EKF origin, which a new takeoff does not move, so `home + height` is not the height of its route
  (`obstacleAssist._takeoffAltitude`). Under the minimum is an **ERROR**, one per leg
  (the worst 5 per task, then a count). The minimum is the mission's `min_terrain_clearance` (meters, default **5**; a
  value that is not a number ≥ 0 is an ERROR). **Where the ground is unknown it is a WARNING "terrain was NOT checked: why"**
  (no internet, outside the dataset, provider `none`), never a pass and never a 0. `missionProblems` takes the provider
  as `options.terrain`; without it the terrain is not looked at (the unit tests of the validator pass none).
- **Terrain providers** (`models/terrain/`, factory `createTerrainProvider(name)`, `PROVIDERS`): `opentopodata` (the
  public API, or your own server at `TERRAIN_URL`, datasets included in the URL and not paced; 100 points per request, 1
  request/s and 1000 a day, so a batch is split, ALL the requests of the server are paced in one queue and every answer is
  kept in memory, failures aside; 10 s per request, and one that fails ends its batch) and `none`. Datasets: `eudem25m`
  (Europe, 25 m: a tower or a tree is not in it), then `mapzen` for what it does not have. **The sea is 0 m**: `eudem25m`
  has none and `mapzen` gives the depth of the bottom, so a negative of `mapzen` is 0 around Europe (`isEuropeanSea`)
  and `null` elsewhere (it may be land under the sea level). A new source (local tiles, a GeoTIFF) is one more entry there with
  `elevations([{ lat, lng }]) → { elevations: (number|null)[], reason }`; nothing else changes. `terrainProvider()` is the
  one the server uses: `TERRAIN_PROVIDER` (default `opentopodata`), or `none` when `NO_ELEVATION=true`. The map's
  elevation profile the editor draws (`POST /map/elevation`, `mapModel.calcElevation`) measures like the validator: the
  same provider and sample points (`terrainSampleSpacing` + `pointsBetween`, shared with the builtin planner too), a relative height over the takeoff ground of the task
  (the client sends `routeMeta: [{ task_id, depends_on, device, altitude_ref, mode_landing }]` per route, without it each route starts from its own point; never where the vehicle is now, so a plan always gives the
  same profile: the preflight compares the real vehicle), `altitude_ref` respected, and a ground it does not know
  is `null` with a `warning` text (never 0 m). Each sample also carries the height the route asks there (`h`, and
  `seg` + `f` between waypoints) and the answer has `routes: [{ altitudeRef, homeElevation }]` and `minClearance`, so the
  client derives the absolute flight height and the clearance itself (`client/src/common/util/elevationProfile.js`,
  tested in `test-elevation-profile-client.js`) and draws in red what the validator would refuse. The plain lookup (`mapModel.ApiElevation`, `GET /map/elevation`, the
  3D scene's YAML) answers an unknown point as `null` too, with `status: 'warning'` and the `reason`. The chart only draws; the minimum clearance is judged by the validator. `pnpm test` runs with `TERRAIN_PROVIDER=none` so no test goes to the network.
- Not covered: obstacles with no catalog entry, the climb out of the takeoff point (the first waypoint is checked, the
  ground under the first meters is not).
- **`POST /missions/validate`** (XYZ, the LLM gate) checks the terrain too: it converts the mission with
  `convertMissionXYZToLatLong` (needs `mission.global_origin`; without it the answer says the terrain was NOT checked, a
  WARNING, and the mission is not refused for it) and runs the same rule through `missionTerrainProblems`. The answer
  carries `terrain: { checked, problems }` (the validator's located shape) and a `[TERRAIN]` block in `report`; a terrain
  ERROR makes `valid` false. A provider call goes out on every validate (the LLM loops it): `TERRAIN_PROVIDER=none` or
  `NO_ELEVATION=true` turns it into the "NOT checked" warning.

The category editor (Settings › Category) edits these four blocks (`subscribers`, `services`,
`actions`, `publishers`). The keys and types it offers come from `GET /api/category/messages`
(`categoryModel.getMessagesType`), DERIVED from what `msgDecode` can decode plus what categories
already declare — there is no hand-kept list (the old `messages.yaml` drifted and was removed).
`PUT`/`POST /api/category/:category` validate the WHOLE catalog with the change applied BEFORE
writing (an edit must not leave an invalid file nor break another interface): `400 { error,
errors: [{path, message}] }`, `404` unknown, `409` already exists. Saving rewrites only that
category's file, so its comments (and only its) are lost.

**PX4 message versions (`px4_ros2`, ROS 2).** Since PX4 1.16 each message has its own version and the topic
carries it (`/fmu/out/vehicle_status_v4`; version 0 = no suffix, as in 1.15). The GCS does NOT handle versions:
`px4_ros2.yaml` hardcodes ONE set of topic names (`_v4`, `_v1`…), the one of the `px4_msgs` compiled on the
rosbridge side (`main`), and nothing detects or tries another suffix. `messageType` carries no version, so the
decoders are untouched. A drone running another PX4 runs PX4's message translation node in its namespace, which
serves the GCS the versions it expects; without it, those slots go `missing` in the watchdog. One interface per PX4
version would not help: rosbridge has a single `px4_msgs`, so it cannot deserialize two structures of one type
name. Adopting a new PX4 = edit the suffixes here once, update `px4_msgs` on the rosbridge side, rebuild the drones'
translation nodes. Decision, versions and limits: `infra/external.md` › Versiones de mensajes de PX4.

**Message Decoding** (`models/msgDecode.js`, NOT under `ros/`, the mirror of `msgEncode`): a
registry, not an if-chain. `decodeMsg` serves every transport: rosbridge (`ros.js`) and MQTT
(`MqttServer.js`) with ROS-shaped JSON, robofleet with the ROS message unpacked from its Flatbuffer
(`decodeFbViaCategory`), and MAVLink (`MavlinkServer.js`) with `mavlink/<MSG>` types (see MAVLink Protocol).
A decoder is picked by `(slot, messageType)` — the `subscribers` key plus the `messageType` that
entry declares — and returns a `TelemetryPatch` (typedef in `models/positions/positionReducers.js`),
which `positionsModel.updatePosition` merges through ordered reducers.

- `sensor_msgs/NavSatFix` → GPS position (slots `position`, `position_rtk`)
- `px4_msgs/VehicleLocalPosition` → `localposition`, converted from PX4's NED: `localposition` is ENU (z up) for every source
- `px4_msgs/VehicleStatus` → `armState` + `flightMode` (canonical, see below), failsafe
- `sensor_msgs/Imu` → Heading from quaternion
- `sensor_msgs/BatteryState` (and its `*/BatteryState*` look-alikes) → Battery percentage

**Several slots with lat/lon: source arbitration** (`gatePosition`, `models/positions/positionReducers.js`;
test `test/telemetry/test-position-sources.js`). DJI categories subscribe `position` (GNSS) AND `position_rtk`
(`/dji_osdk_ros/rtk_position`); there is no `*_rtk` category. It is a param of each subscriber entry, never a
branch on a slot or category name: `priority` (higher wins, default 0) and `fresh_ms` (how long a patch of that
slot keeps blocking lower priorities, default `POSITION_FRESH_MS` = 3000). `decodeMsg` stamps
`positionSource`/`positionPriority`/`positionFreshMs` on a lat/lon patch ONLY when the entry declares one of
them, so a category without them behaves as before. A lower-priority patch is dropped while a higher one is
fresh (server clock, injected as `now`); when the RTK goes quiet GNSS takes over, and when it returns it wins
at once. A dropped patch loses `latitude/longitude/altitude/deviceTime` (altitude is taken as each source
gives it, the datum is open in `TODO.md`), so `POSITION_RECEIVED` and mission tracking only see the position
that was applied. A patch with lat = lon = 0 is never applied and never counts as fresh (any category). The
winner is `position.attributes.positionSource`; a change raises NO Event (a DB row plus a snackbar per switch; near towers the RTK fix flaps). Each source also keeps its own
last fix in `attributes[entry.attribute ?? slot]` (DJI: `position_gnss`, `position_rtk`) as `{ latitude, longitude,
altitude, at, fix }`: `at` = server ms of its last message (age = now - at), `fix: 'nofix'` when it sent 0,0 (then
no coordinates). Winner or not, so the client can show both. The slot that may be absent
(`position_rtk`) needs `watchdog: false`.

**Vehicle state is canonical, never a firmware label.** Three independent axes in
`position.attributes`, vocabulary in `config/status.js`: `armState` (`ARM_STATE`), `flightPhase`
(`FLIGHT_PHASE`, where it is) and `flightMode` (`FLIGHT_MODE`, how it is flown; `isAutonomous(mode)`
/ `controlLevelOf(mode)` say who is in control, derived from the mode). A VTOL has a fourth,
`vtolState` (`VTOL_STATE`: MC / FW / transitioning; MAVLink `EXTENDED_SYS_STATE.vtol_state`), written
ONLY when the vehicle reports one: a multirotor has no such key, not an UNKNOWN. A decoder translates its
message's own codes through `models/vehicleStates.js` (NOT under `ros/`: rosbridge, MQTT and robofleet
all call it) and keeps the raw code in `flightModeRaw` / `flightPhaseRaw`. `UNKNOWN` = the source says
nothing, `OTHER` = a mode the GCS does not tell apart. Consumers compare against the constants, never
against a string: `missionSignals` does, and the client mirrors them (with the text to show) in
`client/src/common/util/vehicleState.js`, guarded by `test/devices/test-vehicle-state-mirror.js`. A new
firmware = a new adapter in `vehicleStates.js` plus a test; no consumer changes. A reducer writes only
the keys a message carries (DJI `flight_status` brings arm + phase, DJI `display_mode` the mode, PX4
`vehicle_status` arm + mode). Two slots can share a messageType (`flight_status` and `display_mode`
are both `std_msgs/UInt8`): the slot, not the type, says which axis it is, so give each its own.

**GPS quality, attitude and telemetry radio** are three more canonical attributes, each replaced whole and stamped with
`at` (server ms): `gps` `{ fix (GPS_FIX), fixRaw, satellites, hdop, hAcc, vAcc }` (m), `attitude` `{ roll, pitch }` (deg,
right side down / nose up positive), `radio` (MAVLink RADIO_STATUS, raw device-dependent units, never dBm). A key the source
does not give is absent, never 0. A `NavSatFix` with status 0 and no covariance gives no `gps`: the DJI nodes never fill it.
RADIO_STATUS is injected by the SiK radio with its own identity (sysid 51, compid 68): `MavlinkServer._vehicleOfRadio` gives
it to the only vehicle on that route, and drops it when several share it. `rate_hz` on a ROS subscriber is rosbridge's
`throttle_rate`; on MAVLink, the stream asked for.

**Control authority and the vehicle's own mission (DJI PSDK).** Same rule, more vocabulary in `config/status.js`:
`controlSource` (`CONTROL_SOURCE`: PILOT / MOBILE_APP / ONBOARD, from `control_mode.device_mode`) + `controlAuthority`
(bool), and `missionExecState` (`MISSION_EXEC_STATE`, the WaypointV2 state push, the SDK enum 0-6, NOT the outdated
`.msg` comment) with `missionExecWp` / `missionExecSpeed`. The event push (`mission_event`, slot of `autonomous_mission`)
becomes `missionEvent` (`MISSION_EVENT`, a stop with its `MISSION_STOP_REASON`); 0x30 (action switch) is dropped by the
decoder. The wrapper delivers every event TWICE: the reducer drops a repeat of `(raw, stamp)` within
`MISSION_EVENT_REPEAT_MS` and keeps the last `MISSION_EVENTS_KEPT` in `attributes.missionEvents` (newest first). A
WP_REACHED sets `wp_reached = waypoint_index + 1` (⚠ 0-based ASSUMED, not verified on the drone); PREPARED / STARTING
reset it to 0. **A stop before the end closes the task**: the reducer returns a `{ missionStopped }` effect,
`positionsModel` emits `EVENTS.DEVICE_MISSION_STOPPED`, `missionSMModel` (`init()` from `server.js`) sends
`deviceStopped` to the task's actor in `RunningMission` → `DeviceStopped` → the task ERROR (CANCELLED for a stop asked
from outside, `USER`), no download, device released. Without it a mission the FC ended (a joystick setpoint during a
pause preempts it, reason 36) left its task running forever. The normal end still comes from `mission_notifier`
(`/GCS/GCSCommand`); the topic's FINISHED is shown, not acted on.

**What differs per category is a param, never a branch on the category name.** `ros.js` hands the
decoder the category's own subscriber entry as `params`; the decoder reads, with defaults:
`battery.scale` (× to percent, default 1 — `100` when the message is 0-1), `gimbal.unit`
(`rad` → degrees), `imu.heading_offset` (default 90). A 0-1 battery WITHOUT `scale: 100` is
rounded to 0 or 1 by the position cache and also reaches the external planner as
`battery_level` (`mission.js`) ~100× too low. At boot, `categoryModel` checks every
subscriber's `(slot, messageType)` against the registry (`hasDecoder`); `LOG_LEVEL=debug` makes
a gap throw. A slot declared in the YAML that nothing consumes gets an explicit `ignore(...)`.

**Per-slot telemetry watchdog** (`models/inspect/telemetryWatchdog.js`, test `test/infra/test-telemetry-watchdog.js`).
`DeviceHealthMonitor` only sees the device as a whole, so one live slot keeps it ONLINE while
`battery` never arrives. The three ingestors call `telemetryWatchdog.record(deviceId, slot)` next to
`rawTap.publish` (before the decode); a timer (`TELEMETRY_CHECK_INTERVAL_MS`) compares every subscribed
slot of the category against `TELEMETRY_SLOT_TIMEOUT_MS`. **On by default for every slot**: an
event-driven one (`vehicle_command_ack`, `threat`) needs `watchdog: false` on its subscriber entry, a
slow one `timeout_s`, or it is a permanent false alarm. A slot that declares `rate_hz` (MAVLink) and no `timeout_s` waits `max(TELEMETRY_SLOT_TIMEOUT_MS, 3 / rate_hz)` (`slotTimeoutMs`), so changing the rate moves the timeout with it. `stale` = arrived then stopped (sensor/node
down), `missing` = never arrived since the device showed up (config: topic name, PX4 version suffix).
The expected slots follow the SAME camera rule as the ROS subscription (`subscribesCamera` in
`category.js`). A device silent as a whole is skipped (that is OFFLINE, not N slot warnings). Only
transitions are reported: a `warning`/`info` Event (snackbar) plus an immediate `DEVICE_UPDATED`. The
state reaches the client as `device.telemetry` (`{ slot: 'stale' | 'missing' }`, `{}` when fine),
added by `DevicesModel.getAll`, shown as a chip in `StatusCard`. It also counts messages for a
smoothed per-slot rate: `GET /api/devices/:id/telemetry` → `{ slot: { health, hz, ageMs } }`, polled
by the device messages page. Timestamps and counts only, never content — the content is `rawTap`'s. Dependencies are injected in
`start()` from `server.js`: `models/devices.js` imports the watchdog, so it cannot import back.

**Radio link quality** (`models/radio/`; test `test/infra/test-radio-link.js`). The GCS's Ubiquiti is an access point
(AirOS 8, PtMP): ONE SNMP walk of its station table (`ubntStaTable`, `1.3.6.1.4.1.41112.1.4.7.1`, indexed
`<wlan>.<MAC>`) gives signal, noise floor, rates and capacity of EVERY drone associated to it, so nothing is asked of
the drones. `ubiquitiSnmp.js` (`fetchStations`/`parseStations`, `net-snmp`), `linkQuality.js` (pure: SNR = signal -
noise, `LINK_LEVEL` good/fair/poor/lost/unknown with hysteresis, `findStation`), `radioLinkMonitor.js` (poller started
from `server.js`, dependencies injected like `telemetryWatchdog`). A device is found in the table by
`attributes.radioMac` (wins) or `radioIp` (attribute group `radio`, the radio's own address, NOT the companion's); a
device with neither is not tracked and `device.link` is null. **SNMP v1**: the 2018 AirOS 8 answers it and times out on
v2c (`RADIO_SNMP_VERSION`). Env: `RADIO_AP_HOST` (empty = the whole thing is off), `RADIO_AP_COMMUNITY`,
`RADIO_POLL_INTERVAL_MS`, `RADIO_SNMP_TIMEOUT_MS`. `lost` = the AP answers and the station is absent; `unknown` = the
AP does not answer; both only after 3 polls in a row. Events (`RadioLink`) only for poor/lost and the way back, never
for good↔fair, and none for a drone that is simply off when the server boots. It reaches the client as
`device.link` (`DevicesModel.getAll`) and a level change is re-broadcast at once as `DEVICE_UPDATED`. Read: CCQ and
distance are not (see `TODO.md`); the byte counters are Counter64, which v1 does not have.

**Ping to the onboard computer** (`models/radio/hostPingMonitor.js` + pure `pingStats.js`; test `test/infra/test-host-ping.js`).
The radio's SNR is only the radio hop; this measures the real path to the companion computer and works with any radio.
A device with `attributes.companionIp` (attribute group `companion`, an IPv4; NOT a connection address, a device has
none) is pinged every `PING_INTERVAL_MS` (2 s) with Linux iputils `ping -c 1 -W 1` through `execFile` (no shell), over a
window of `PING_WINDOW` (20) samples: RTT, jitter (mean |Δ| of consecutive answers) and loss. Levels reuse `LINK_LEVEL`
(good: loss ≤5 % and avg <50 ms; fair: ≤15 % and <150 ms; else poor; 3 pings in a row without answer = lost; first
pings = unknown), same Event policy as the radio (poor/lost and the way back, nothing for a computer that is off at
boot, action `PingLink`). It reaches the client as `device.latency` and a level change is re-broadcast at once as
`DEVICE_UPDATED`. **Needs `ping` on the host that runs the server** (`PING_ENABLE=false` turns it off): if it is
missing (ENOENT) it logs once and stops itself. `infra/compose/compose.base.yaml` runs the stock `node:20` image, whose
`ping` is not verified; `server/Dockerfile` (not used by the compose files) is `node:slim` and has none. Linux flags
only: `-W` is milliseconds on macOS.

**Message Encoding** (`models/msgEncode.js`, NOT under `ros/`): a registry by msgType, the mirror of
`msgDecode` on the way out. The structure of a message depends only on its msgType and is the same for
every protocol (rosbridge JSON, the same JSON over MQTT, robofleet = ROS messages packed in Flatbuffers),
so it is encoded ONCE, before the gateway: `commandsModel.sendToDevice` (commands) and the raw routes
`/ros/publish` and `/ros/action_send_goal`. The transport primitives (`callService`, `sendActionGoal`,
`PubRosMsgOnce`, `MqttServer`) receive the message already encoded and never encode. Three layers for a
command: `commandRegistry` (what is sent, domain) → `encodeMsg(msgType)` (its shape) → gateway (packing).
An encoder that needs several messages in order on the same endpoint returns `sequence([...])`
(`commandEncoders.js`; PX4 Gimbal = take control with CONFIGURE, then PITCHYAW): `sendToDevice` sends
them in order and stops at the first one that fails. NaN goes to rosbridge as the bare `NaN` literal
(`stringifyKeepingNaN`, the `transportFactory` of `rosConnection.js`); MQTT's JSON would turn it into null, so its envelope
names the NaN fields instead (`nan`, see MQTT Protocol).
Every msgType a command endpoint uses must be registered (an encoder or an explicit `passthrough`);
`commands.js` checks it at boot. `test/fixtures/golden/msg_encode_golden.json` froze the old `rosEncode` output.

### ROS Module Layout (`models/ros/`)

The ROS integration is split by responsibility. **`ros.js` is the facade and the
ONLY file allowed to bridge the ROS world and the business world** — it imports
the business controllers (`devices`, `mission`, `positions`) and wires their
effects into the pure transport primitives. The transport files below must stay
free of business-controller imports.

| File                  | Responsibility                                                                                                                                                                                                                                |
| --------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ros.js`              | Facade (`rosModel`). Resolves `uav_id → {name, category}`, resolves per-category message config via `categoryModel` (`resolveCategoryConfig`), builds every ROS name (`buildDeviceName`), injects business callbacks, delegates to primitives |
| `rosConnection.js`    | Connection lifecycle: connect, auto-reconnect (30s), inject connected/disconnect handlers                                                                                                                                                     |
| `rosSubscriptions.js` | Subscription primitives: `subscribeTopics`/`unsubscribeKey`/`unsubscribeAll`/`subscribeOnce`. Keeps `activeSubscriptions` (opaque subscriptionKey → listeners); no category/camera/topic-name knowledge |
| `rosDiscovery.js`     | Lazy subscription: `watchTopics`/`unwatch`/`unwatchAll` wait (one rosapi `topics` call per tick, with a timeout) until a set of topics exists in the graph, without subscribing. Keeps the pending keys; no category/topic-name knowledge |
| `rosPublishers.js`    | Publish primitives: `PubRosMsgOnce` (validated one-shot) and `startPeriodic`/`stopPeriodic`/`stopAllPeriodic` (advertised topic + interval, e.g. the GCS heartbeat). Keeps `activePublishers` (opaque key → topic + timer); no category/topic-name knowledge |
| `rosServices.js`      | ROS service calls: `callRosService` (primitive) + `callService` (receives the already-built service name + type; no config lookup)                                                                                                            |
| `rosAction.js`        | ROS2 action lifecycle + registry (see below). Device-layer methods receive the already-built `actionServerName`; no config lookup nor name-building                                                                                           |
| `rosInspect.js`       | Read-only rosapi introspection (topics/services/types/action servers)                                                                                                                                                                         |
| `rosValidateMSG.js`   | Message structure validation against type maps                                                                                                                                                                                                |
| `ros2ActionClient.js` | Alternative action client (`callOnConnection`); currently unused                                                                                                                                                                              |
| `index.js`            | Module barrel exports                                                                                                                                                                                                                         |

**Config resolution lives ONLY in the facade.** `categoryModel` (in
`models/category.js`) is the single source of truth for the interface files
(`config/devices/interfaces/`) — it is the ONLY module that reads them (through
`models/interfaces/`). No file under `models/ros/` reads them.
The facade resolves per-category message config through one helper and builds
every ROS name through another:

- `resolveCategoryConfig(category, block, type)` → `categoryModel.getCategory(category)?.[block]` (with `type`, the single entry). `block` is `'subscribers' | 'publishers' | 'services' | 'actions'`. Using `categoryModel` (not a frozen `readDataFile` snapshot) means a runtime category edit is picked up immediately.
- `buildDeviceName(name, entry)` → `/${name}${entry.name}`. Device names are stored WITHOUT a leading slash and every config `name` starts with one, so every resulting topic/service/action name is absolute (`/agv_1/odom`). All four blocks use this one helper, so a device's topics, services and actions resolve identically. Both live in `models/ros/rosNames.js` (pure). The SUBSCRIBERS use `buildTelemetryName`, which is the same unless the device has `attributes.slow` (ROS-only attribute group 'ros'): its companion runs a relay that republishes the telemetry at a lower rate, read from `/<device>/slow<topic>` (only those cross the link; rosbridge's own `throttle_rate` would drop them on the GCS side, after they crossed). Services, actions and publishers never move. It replaced the `px4_mavros_slow` interface (`common/migrations/deviceSlowRelay.js`).

**Lazy subscription** (`ROS_LAZY_SUBSCRIBE`, default ON). A subscriber is a node of the ROS graph, so subscribing every
registered device at connect filled `ros2 topic list` with topics nobody publishes. `subscribeDevice` now leaves the
device `pending` (`{ state: 'pending' }`) and `rosDiscovery` looks every `ROS_DISCOVERY_INTERVAL_MS` (default 10 s):
the first topic of the device that EXISTS in `/rosapi/topics` activates ALL its slots and its heartbeat (a publisher
is a topic as well), for good — no going back to pending while ROS stays connected. **Existence, not
`/rosapi/publishers`**: that service walks ROS nodes and PX4's uXRCE-DDS agent publishes from a bare DDS participant,
so it answered `publishers=[]` for `/uav_1/fmu/out/*` (`ros2 topic info` said 1) and the device never activated. The
cost is a false positive: a topic someone else merely subscribes to (rqt, `ros2 topic echo`) is listed, and its device
is subscribed early. A ROS disconnect or `unsubscribeDevice` clears the pendings, so the next connect starts
over. rosapi is fragile (a bad request kills it and calls then never answer): the call has a timeout, a failure
only skips the tick (warn once, info when it answers again) and the devices stay pending. `ROS_LAZY_SUBSCRIBE=false`
restores the eager behaviour, and ROS1 uses it automatically (never run against a ROS1 master). If the version
cannot be resolved at connect (rosapi down) it defaults to ROS1, i.e. eager.

**On-demand slots and the lidar point cloud** (`models/lidar/`; tests `test-point-cloud.js`, `test-lidar-stream.js`,
`test-lidar-frame-client.js`). A subscriber entry with `on_demand: true` (px4_ros2 `lidar_3d_points`, `PointCloud2`) is NOT
subscribed with the device (`subscribeDevice` skips it, so the lazy watch never lists it) nor watched: a cloud is ~5.7k
points at ~10 Hz ≈ 1.8 MB/s per drone before rosbridge's base64. A viewer opens it: client `lidar:subscribe {deviceId, level}`
(`LIDAR_SUBSCRIBE`, answered by `LIDAR_STATUS` → `{ lidarStatus: {deviceId, ok, reason?, level?} }`, targeted like
`raw:status`; reasons in `LIDAR_REJECT`) → `lidarStream` (`start()` in `server.js` injects ROS, devices and the socket)
→ `rosModel.subscribeOnDemand` with rosbridge's `throttle_rate` (`throttleMs` in `subscribeTopics`) = the quickest level
asked. One ROS subscription per device serves every client and it closes with the last viewer, or when the socket closes
(`onClientClose`), or the device is edited/deleted (`deviceGone`, via `unsubscribeDevice`); on a ROS reconnect
`reopenAll` opens again what is still watched. A frame is parsed by the message's own `fields` (`parsePointCloud2`, never
a fixed layout), then cut per level (`LIDAR_LEVELS`: low 1000 pts @2 Hz, medium 4000 @3 Hz, high 12000 @5 Hz;
`reducePoints` = a voxel grid whose cell is found by BISECTION to fill ≥90% of the budget, so the count is smooth from one
frame to the next and a dense near wall is not crushed by the far points; stride as last resort. A cell that grew from a
guess left 720 of 4000 points and flickered right at the ceiling, which `test-point-cloud.js` now pins) and sent as a BINARY WS frame only to the clients of that level (`encodeLidarFrame`, type 2, floats aligned;
wire format in `lidarFrame.js`, mirrored by `client/src/common/util/lidarFrame.js`). A message that is not due for any
level is not even parsed. `sendBinaryToClient` DROPS the frame when the client's socket has >4 MB buffered (the camera
pushes ~10 MB/s down the same socket, so a tight limit starved the lidar; the camera's own limit is the lower one, 1 MB). The slot belongs to the
capability **`lidar_3d`** itself (one capability: having the lidar is what lets the GCS watch it; no separate "stream"
switch). It is `onboard`, so a generic `'*'` model on px4_ros2 does NOT get the slot, and an x500 turns it on in
`attributes.capabilities`. Slots are named by what they carry (`lidar_3d_points`, a `PointCloud2`); a 2D lidar will
get its own (`lidar_2d_scan`, a `LaserScan`: another viewer). Coordinates stay in the sensor frame (x forward, y left,
z up): no TF, no world accumulation yet.

**The raw inspector reads the cloud too, as a summary.** An on-demand slot never goes through `makeOnMessage`, so `rawTap`
would get nothing from it. When `raw:subscribe` is accepted for `LIDAR_SLOT`, the router calls `lidarStream.inspect`
(`raw:unsubscribe` → `uninspect`, a closed socket → `removeClient`): the device's `entry.inspectors` keep the topic open at
`INSPECT_INTERVAL_MS` (1 s, next to the viewers' levels in `_retune`) and each arrival goes to `rawTap.publish`
(`publishRaw`, injected in `server.js`) as `sampleOfPointCloud(msg)`: the message WITHOUT its `data` (~2 MB of base64) plus
`points`, `data_bytes` and `sample`, the first `SAMPLE_POINTS` points decoded from the head of the buffer. No binary frame
is sent and the cloud is not parsed. Any other slot is ignored by `inspect`. The messages page lists a slot only when the
device has its capability (below), so an inspector for a device that cannot stream stays silent.

**Periodic publishers.** A category may declare a `heartbeat:` block in `devices_msg.yaml` (`name`, `messageType`, `rate_hz`, `message`) — NOT under `publishers:`, which feeds `commandRegistry` and would expose it as a command. `subscribeDevice` starts it through `startPeriodic` under the device id and `unsubscribeDevice` stops it; `message` holds the constant fields and the facade stamps `timestamp` each tick. px4_ros2 uses it for the `telemetry_status` GCS heartbeat PX4 needs to arm when `NAV_DLL_ACT > 0`.

**Two-layer pattern (topics, services and actions).** Each has a pure primitive
that takes already-resolved ROS names/types. The facade resolves the config +
builds the name, so the primitives never touch `devices_msg`, `categoryModel`,
or name-building:

- Topics: `subscribeTopics({key, topics})` ← `subscribeDevice({id, name, category, camera})`. The facade resolves the subscriber list, decides camera gating, builds each topic name with `buildDeviceName`, and closes `deviceId`/`category`/`slot` into each topic's `onMessage`; the primitive only opens/closes ROSLIB listeners under an opaque key. `subscribeTopic({topic, messageType, onMessage})` reuses the same primitive for ad-hoc, device-less subscriptions keyed by topic name.
- Services: `callRosService({service, messageType, message})` ← `callService({name, type, service, serviceType, request})` — the facade passes the built `service` name + `serviceType`; the primitive only encodes + calls.
- Actions: `sendRosActionGoal({actionServerName, actionType, message})` ← `sendActionGoal({actionServerName, actionType, type, message})` — the facade builds `actionServerName`; the device-layer method only encodes + delegates.

The facade exposes both layers; the device-layer resolves `uav_id` first. The
device-layer facade methods carry a `Device` suffix to set them apart from the
primitives and the `*Ros*` raw methods: `callServiceDevice`,
`publishTopicDevice`, `sendActionGoalDevice`, `getActionStatusDevice`,
`cancelActionDevice` (each takes `{uav_id, type, ...}`). `rosController` mirrors
those names for its non-HTTP callers (e.g. the ROS gateway); the
HTTP handlers keep the `*Handler` suffix. `unsubscribeDevice(id)` unsubscribes
one key, or ALL keys when `id < 0` (`-1` on disconnect).

**ROS2 Actions** (`rosAction.js`): unlike fire-and-forget topics/services,
actions are long-running (goal → feedback → result/cancel), so their state lives
in a `registry` Map keyed by action-server name (one entry per server). **Invariant:
every cancellation goes through the registry via `cancelAction`/`cancelRosAction`** —
never cancel by raw goalId outside it, or the registry goes stale. HTTP routes:
`/ros/action_*` (device-layer, by `uav_id`+`type`) and `/ros/action_*_raw`
(primitive, by raw action name — used by the MCP server).

### LLM Chat Integration

**Architecture** (`models/chat/`):

Where a file lives says which engine it belongs to (the engines are explained below, under "The engine of a chat"):

| Folder | What | Files |
| ------ | ---- | ----- |
| `legacy/` | the engine the GCS runs itself: its LLM turn loop, tools and approvals | `chat.js` (`MessageOrchestrator`), `mcpClient.js`, `toolApproval.js`, `toolApprovalStore.js`, `approvalSweeper.js`, `subAgentManager.js`, `subAgentRegistry.js`, `subAgentSweeper.js`, `turnContext.js`, `allowedTools.js`, `runRecord.js`, `handlers/` (the LLM providers) |
| `eve/` | the bridge to an eve agent, which runs its own loop | `eveClient.js`, `eveEvents.js`, `eveRelay.js`, `eveOrchestrator.js` |
| root | what BOTH engines use, and the registries that tell them apart | `chatHistoryManager.js`, `chatEvents.js`, `inputAudit.js`, `messageProjection.js` (stores and events); `contextWindow.js` (model limits); `chatEngines.js`, `chatAgentRegistry.js` (registries) |
| `agents/` | the legacy agent profiles (`*.md`). Stays at the root: other repos name this path (`mcp_server`, `llm_mission_evaluator`, `gcs_eevee_assistant`) | `index.js`, `*.md` |

A file that both engines import goes in the root, never in one engine's folder; `legacy/` and `eve/` never import each other (they meet in `chatEngines.js` and in the controller). The names below are given without their folder.

- **Message Orchestrator** (`legacy/chat.js`, `MessageOrchestrator`): central turn loop — builds context, calls the LLM, dispatches tool calls (MCP + local), recurses until the turn finishes or hits the iteration cap
- **LLM Factory** (`legacy/handlers/llmFactory.js`, `LLMFactory`): picks a handler by `LLMProvider` (`config.js`). Three transports, not one class per vendor:
  - **Responses API** → `openaiHandler.js` (OpenAI only — no third party implements it, so it keeps server-side conversations, `reasoning` items and `allowed_tools`)
  - **Chat Completions** → `openaiCompatibleHandler.js` (`ollama`, `llamacpp`, `openai-compatible`), parametrized by `baseURL` + a preset from `handlers/compatibleProviders.js`
  - **Vendor APIs** → `geminiHandler.js`, `antropicHandler.js`
- **Adding a local/compatible server** (vLLM, LM Studio, OpenRouter…) is an entry in `compatibleProviders.js`, NOT a new class.
- **Capability rule** (`compatibleProviders.js`): `capabilities` may only shape the OUTGOING request. Parsing is unconditional and defensive, because a server can stop honouring a declared capability without notice (llama.cpp#20198 turned `arguments` into a parsed object). An `if (capabilities.x) parseA() else parseB()` is a subclass hiding in an object.
- **Two parsing invariants** for compatible servers: detect tool calls by the PRESENCE of `tool_calls` (llama.cpp reports `finish_reason: "tool"`, not `"tool_calls"`), and accept `arguments` as string OR object.
- **Agent profiles** (`agents/*.md`): system prompts as Markdown files with YAML frontmatter, loaded by `agents/index.js`. Each `.md` is a distinct agent persona/tool-set (e.g. `default.md`/`default2.md` general chat, `defaultFast.md`/`plannerFast.md` lighter/faster profiles, `planner.md` the full mission-planning agent — see `mip_planner`/MCP `submit_mission_plan` flow, `verification-mission.md`, `agv.md` for ground vehicles). **`planner.md` is the source of truth; `plannerFast.md` must stay in sync with it** — see PR history for past drift bugs.
- **Sub-agents** (`subAgentManager.js`, `subAgentRegistry.js`): a chat can spawn child agents (e.g. a verification pass) tracked in an in-memory registry keyed by parent `chatId`; `getContextParams`/`removeSubAgent` let the orchestrator resolve/clean them up
- **Chat history** (`chatHistoryManager.js`, `messageProjection.js`; `legacy/turnContext.js` builds each turn's context from it): persistence and per-provider message-shape projection, so history stored once in DB can be replayed into any provider's expected format
- **MCP Client** (`mcpClient.js`): Model Context Protocol client for UAV-specific tools, backed by the `mcp_server/` submodule
- **Usage tracking** (`chatEvents.js` + `ChatUsage` model): token usage tracked per request/turn/chat
- **Context window** (`contextWindow.js`): `context` in `GET /chats/:chatId/usage` is the input of the LAST request (the totals add the same context once per request) and the model's input limit. The limits are a table by model name: add the new model there, a missing one is `limit: null`. It only informs: the legacy engine never compacts, it sends the WHOLE history (`_runTurn`), and a request over the limit is the provider's error. eve compacts on its own

**MCP Server Integration:**
The project includes an external MCP server as a git submodule (`mcp_server/`):

- **Location**: `mcp_server/` directory (git submodule from https://github.com/arpoma16/muav_gui_mcp.git)
- **Purpose**: Provides UAV-specific tools for LLM integration (mission planning, device control, telemetry queries)
- **Protocol**: Supports both STDIO and SSE transport modes
- **Features**:
  - Auto-reconnection with exponential backoff (2s → 32s over 5 attempts)
  - Detects connection errors (ECONNREFUSED, ECONNRESET, socket hang up)
  - Integrated with server via `mcpClient.js`
- **Development**: Can be debugged independently using VS Code Debug panel or MCP Inspector
- **Configuration**: Enable/disable via `MCP_ENABLE` in `.env`, configure transport in `MCP_CONFIG`

**Tool Calling Loop:**

- Max 25 iterations (18 for `capability: high` agents such as the planner) to prevent infinite recursion (`chat.js`); an agent overrides it with `maxIterations:` in its frontmatter (`agv.md`: 40)
- Tools: Mission planning, device control, sensor queries
- Tool results fed back to LLM for context-aware responses

**Human-in-the-loop gate for flight tools** (`toolApproval.js`, `toolApprovalStore.js`,
`approvalSweeper.js`, `ChatToolApproval` model):

Tools in `TOOL_APPROVAL_REQUIRED` park the whole tool-call batch until an operator
answers. The invariants, in order of how badly they break things if ignored:

1. **The approval binds to the frozen, serialised input — never to the intent.** The
   resolved input (context params already merged) is hashed at park time, and re-checked
   against the value about to run. Resuming NEVER re-asks the model: a model asked twice
   can answer twice, and the operator approved the first answer.
2. **Free text approves nothing.** Only a structured `{requestId, optionId}` on
   `chat:tool_approval_response` decides. With several requests open, no amount of
   "yes, go ahead" disambiguates which one it meant.
3. **A stale answer never re-opens a decision.** `resolve` is an atomic
   `UPDATE ... WHERE status='pending'`, so with several operators the first write wins
   and the rest are told. `claimExecution` is the same trick on `executedAt IS NULL`,
   which is what stops a double click flying the mission twice.
4. **Expiry is swept, not just recorded.** A parked turn holds a `function_call` with no
   result, which providers reject on the NEXT request — so `approvalSweeper` expires and
   then RESUMES the turn with rejected results, keeping history well-formed.
5. `rejected` ≠ `failed`: a denied call never ran. Collapsing them destroys the audit trail.

The parked turn releases the chat lock, so the operator can still talk (and answer).
Pending requests live in the DB, so they survive a reload and a server restart.

**Inbound/EventBus Integration:**

- `CHAT_USER_MESSAGE` (WS inbound) → `WebsocketInboundRouter` → `chatController.processMessage` (direct dispatch)
- `CHAT_CREATED` → notifies the client a new chat was created (outbound via subscriber)
- `CHAT_ASSISTANT_MESSAGE` → Broadcasts response to clients via WebSocket

**Stopping a response (both engines):** `POST /api/chat/chats/:chatId/cancel` routes through
`chatEngines.engineOf`, like sending. Legacy owns one `AbortController` per active turn;
its signal reaches session creation, all provider requests (including fallbacks), and MCP calls.
The same signal follows the entire tool/retry recursion. Stop prevents later tool dispatch and
assistant output, closes unanswered tool calls with cancelled results, cancels pending/unexecuted
approvals and drops the interrupted provider session. The per-chat mutex remains held until
cleanup finishes. Eve uses its existing cancel endpoint and keeps the relay reading until the
durable `turn.settled {outcome:"cancelled"}` confirms termination; a Stop during initial session creation waits
for the accepted message before cancelling it. Errors return HTTP 500 so the UI can retry.
Cancelling processing does not reverse device commands already dispatched or completed tool effects.

**eve Agent Bridge (`eve/`: `eveClient.js`, `eveEvents.js`, `eveRelay.js`, `eveOrchestrator.js`):**

A second, parallel orchestrator that talks to an `eve` agent (`gcs_eevee_assistant`, a sibling
checkout at `../gcs_eevee_assistant` relative to `llm_planner_gcs/`) over its `<base>/v1/session` HTTP
API. Opt-in per chat via `chat.metadata.engine === 'eve'` (set at creation, `POST /api/chat/chats
{agent:"monitor"}` or `{engine:"eve", agent?}`; see "The agents of a chat" below); everything else keeps using `MessageOrchestrator`/`mcpClient.js` unchanged and
`chatEngines.engineOf` (below) is the only branch point. eve is its own full orchestrator (tool loop,
sub-agents, sandbox): this bridge does not reimplement any of that. Plan (active), decisions and what is
still unverified: `docs/plans/eve.md` (in `multiuav_gcs/`).

**It does not wait for the answer.** A turn can wait on a human for hours, so `EveOrchestrator.processMessage`
only sends the message and makes sure `EveRelay` is reading; what comes back reaches the client through the
same events the legacy path uses (`CHAT_ASSISTANT_MESSAGE`, `CHAT_BUSY`, `CHAT_TOOL_APPROVAL_*`) plus
`CHAT_ACTIVITY` (running / planning / awaiting_input, only eve reports it).

**eve 1.21, session stream v27.** The bridge speaks HTTP/NDJSON by hand (it does not import the `eve`
package), so nothing fails to compile when eve's protocol moves: an eve upgrade means re-reading
`eve/dist/src/protocol/session-events/` and the fixtures. Shapes: `families/*.d.ts` of that folder.

- `eveEvents.js`: a PURE state machine over the facts (`reduceEvent(state, event) → {state, effects}`).
  A turn ends on `turn.settled` (`outcome` completed | failed | cancelled). `turn.paused` parks it on the
  interactions it names (the reader stops); sub-work (a subagent) is a `task.*` inside a running turn. The
  answer is the text of the `content.completed` parts `turn.settled.reply` names (`phase:"reply"`); the
  `phase:"narration"` texts ("Consultando…") are interim and not persisted. A message eve refuses without
  starting a turn (`delivery.settled` refused | failed | ignored, no `turnId`) ends the wait as a failure.
  Progress records (`content.delta`, `call.input`, `call.progress`) are ignored. Hidden calls: skills,
  `control`, `hidden` capabilities and `eve__search` (the agent looking up its own tool catalog).
- `eveRelay.js`: one background reader per chat. Persists the cursor and the turn state in
  `chat.metadata` (`eveCursor`, `eveTurn`) after every fact that changes something, reconnects with
  backoff. At-least-once: a crash between an effect and the cursor save replays that one fact (the audit is
  idempotent, a persisted item is not).
- `eveClient.js`: HTTP. Agents come from `config.EveAgents` (eve cannot list them). `createLineReader` turns
  the wire records into `{event, at, next}` items. **Never build a URL from `child.opened.stream`**: eve
  fills it with its agent-local route (`/eve/v1/...`), a 404 under `dev:all`. `/info` is operator-only since
  eve 1.0 (403), so the client has no `getInfo`.
- Persisted items reuse the legacy shapes (`function_call`, `function_call_output`, `text`) so REST history and
  `ChatMessages` need no change. Narration texts and task events are NOT persisted.
- **Tokens:** each `usage.recorded` is one `ChatUsage` row (`provider: 'eve'`, model and latency from the
  `model.started` of the same run), so `GET /chats/:chatId/usage` works for eve chats. `responseId` is
  `<sessionId>:<line>:<index>`, which makes a replayed fact a no-op (`recordUsage({once: true})`). eve's
  `inputTokens` includes the cached ones. A parent's `totals` do NOT include its children's (each child chat has
  its own): `subagents` in the same answer is their sum, at any depth, for both engines (`getSubagentUsage`).
  eve also reports on the parent what a delegated call spent (`owner: {callId}`, `delegated-late`): `eveEvents.js`
  drops those, or they would count twice.
  Chats from before this have no rows (not backfilled).
- **How a turn ended:** `GET /api/chat/chats/:chatId/status` → `{ status, error, agent, sessionId }`
  (`EveOrchestrator.getTurnStatus`): `idle | running | waiting | done | error | cancelled`. For programs that poll
  instead of listening to the WebSocket. `error` lives in `eveTurn.error`, not in the history. 501 for a legacy chat.

**The stream is LINES, and the cursor is `{line, index}`.** A commit `{at, facts: [...]}` holds every fact
of one transition; a stored `{progress}` is one preview. Each is one position, and `startIndex` counts
lines, not facts. `{$eve: ...}` records are transport: `position {next}` moves the cursor past lines with
nothing for this reader, `stream.lease-ended` / `stream.ended` close the read, heartbeats and live progress
are dropped. `eveCursor` is the next fact to handle: the read asks for `startIndex = line` and skips that
line's facts before `index`, so stopping in the middle of a commit (a reader parks on `turn.paused`, which
shares its commit with the `interaction.opened`) never handles a fact twice. **eve's stream is durable and
replays from line 0 unless a `startIndex` is passed**: without it every follow-up re-reads the previous turn.
A stream of another version (`x-eve-stream-version` ≠ 27) or a v26 line (a session eve 0.x started; eve 1.x
cannot resume them, its local World moved to SQLite) is `EveStreamVersionError`, a 409 the relay does not
retry. A chat from eve 0.x keeps an `eveStreamIndex` (an event count) nothing reads.

**Child sessions.** `child.opened` attaches the existing eve child session as a persisted chat with
`parentChatId`; it also handles delegation inside workflow tools such as `request_mission_plan` (owner
`{taskId}` instead of `{callId}`). The child ID is derived from parent chat ID and session ID, so discovery
replay preserves its cursor. `eveAgent` remains the parent's configured endpoint; `eveAgentName` is the
child's display name. Each child has its own relay, history and cursor. Its brief (the text of its
`delivery.consumed`) is stored once. **A child's approvals are answered in the parent**: eve relays them
(`interaction.opened` with `origin`, which carries the child's call and input), so the child's reader shows
no card, writes no `requested`/`decided` row, and does not stop at its own `turn.paused` (it would have
nobody to wake it). Its `executed` row and the parent's `decided` one share the child's `callId`.
`GET /api/chat/subagents/:parentChatId` includes persisted Eve children and resumes unread/running
children after a restart. History access also resumes these readers. Completed or parked readers
are not restarted by polling. Chat creation uses `findCreateFind` to avoid implicit SQLite transactions
overlapping between parent and child readers. Existing chats are not backfilled.

**Approvals.** `interaction.opened` → `CHAT_TOOL_APPROVAL_REQUESTED` with the same `InputRequest` the legacy
engine sends (`requestId` = eve's `interactionId`; an `approval` of a call becomes `tool-approval`, with the
tool and input of the `call.requested` it gates), plus `options` (eve: `approve`/`deny`) and no
`expiresAt`/`inputHash`. The answer goes `chat:tool_approval_response` → `chatController.respondToApproval` →
(eve) `EveOrchestrator.respondToInput` → `POST {answers: [{interactionId, optionId, text?}]}` (`eveClient.sendAnswers`
translates `requestId`; eve 1.x answers 400 to any body field it does not know). Rules, in order of how badly
they break things:

1. **Fail-closed on `decided`.** The operator's decision is written to `ChatInputAudit` BEFORE it is sent; if
   that write fails, nothing is sent, the card stays (`CHAT_TOOL_APPROVAL_FAILED`) and they can retry.
   Everything else in the audit is best-effort (`requested`, `executed`, and all of the legacy engine, where
   `ChatToolApproval` already is the gate).
2. **Free text approves nothing.** Sent while an approval is open it WITHDRAWS it (eve outcome `withdrawn`,
   reason `superseded-by-message`; audit `ignored`).
3. **An eve card leaves when eve confirms (`interaction.settled`)**, not when the operator clicks. Its
   outcome reaches the audit and the client translated (`toAuditOutcome`): `accepted` → approved (denied if
   the option was `deny`), `declined` → denied, `withdrawn` → ignored, `interrupted`/`abandoned` → cancelled,
   `expired`, `invalid`/`failed` → invalid.
4. The open approvals live in `metadata.eveTurn.pending`, so they survive a reload and a restart.

`ChatInputAudit` (`models/chat/inputAudit.js`) is an append-only record for BOTH engines, one row per event
(`requested|decided|executed`), no FK to `Chat`. Unique on `(engine, requestId, kind, source)`: replaying a
stream cannot duplicate a row. `responderPrincipalId` stays null (the GCS has no users).

Two lists decide which tools need a person: `TOOL_APPROVAL_REQUIRED` here and `FLIGHT_CRITICAL_TOOLS` in the
eve repo (`connections/multiuav-gcs.ts`). `test/chat/test-eve-flight-tools-contract.js` fails if this server gates a
tool eve does not.

**Retention (read before production).** For `private`/`unknown` audiences outside development eve asks its World
to delete a session when it ends (retention 0): finished turns become unreadable (`410 session_expired`, the
relay reports it and stops). Our persisted items are then the only copy. `experimental.workflow.retention:
"default"` in the agent's `agent.ts` keeps eve's copy; its duration is not documented.

**Monitor agent** (`models/chat/missionMonitor.js`, test `test/chat/test-mission-monitor.js`; off unless
`MONITOR_ENABLE=true` with `MONITOR_AGENT`, default `monitor`, in `EVE_AGENTS`). One eve chat per running mission
(`chat_monitor_<missionId>`). The GCS writes in it on a raised incident of severity critical or warning, a failed task
(`TASK_FAILED`) or a block with no manoeuvres left (gathered
for `MONITOR_COALESCE_MS`, 3 s), every `MONITOR_SUMMARY_MS` (2 min, `0` = off, skipped when nothing changed) and
once when the mission ends. While a turn runs or an approval is open nothing is sent (free text withdraws the
approval): it waits. `MONITOR_MAX_TURNS` (40) per mission, summaries at most half. eve is health-checked first; down
means back off (5 s to 5 min). Shadow mode is enforced in the eve repo (`MONITOR_SHADOW`).

- Obstacle, relief and decision routes reach agents as MCP tools (`mcp_server/src/tools/recovery.ts`):
  `get_obstacle_context`, `wait_at_obstacle`, `execute_obstacle_manoeuvre`, `propose_relief`, `launch_relief`,
  `answer_failure_decision`. The three that move a vehicle (or may) need approval. A manoeuvre id expires in 120 s
  (`MANOEUVRE_PROPOSAL_TTL_MS`, less than an approval lasts): after that the agent reads and asks again.

- `GET /missions/:id/status` (`models/mission/missionStatus.js`): the mission in one compact answer for an agent.
  `null` = no data; telemetry values carry their age.
- Events to compare the monitor with what was ordered (`missionRecords.js`): `agent_assessment`
  (`POST /missions/:id/assessments`: `severity`, `recommendedAction`, `taskId?`, `deviceId?`, `reason`) and
  `mission_order` (every pause/resume/abort asked, `requestedBy` `operator`|`agent` from the body, `outcome`).

Requires, for local dev: `mcp_server` in `http` transport (`:3001/mcp`) and `gcs_eevee_assistant` running
(`pnpm dev:assistant` on `:2000`, or `dev:all` on `:3300` with one path per agent; needs Node 24, this
server runs on Node 20). Env: `EVE_ENABLE`; `EVE_AGENTS` (JSON `{"assistant":"http://localhost:3300/eve/assistant"}`; a value may be an object `{"url", "description", "suggestions"}` for the agent picker)
or, for the single `dev:assistant` agent, `EVE_URL` (default `http://127.0.0.1:2000`; the `/eve` mount is added
if missing); `EVE_DEFAULT_AGENT` (which EVE agent answers when only the engine is known: `{engine:"eve"}` with no
`agent`, a chat whose metadata lost its agent) — NOT the agent a new chat of the panel starts with, that is `CHAT_DEFAULT_AGENT`.
In production eve rejects everything but Vercel OIDC unless the agent's
`channels/eve.ts` configures `eveChannel({auth})` with service auth.

**The agents of a chat** (`models/chat/chatAgentRegistry.js`, test `test-chat-agent-registry.js`; HTTP in
`test-chat-create-agent.js`). ONE list of what a person can start a chat with, whatever engine runs it: the legacy profiles a
user may pick (`userAgents`: `default`, `defaultFast`, `agv`) first, then the eve agents of `EVE_AGENTS` (only with
`EVE_ENABLE`). `GET /api/chat/agents` → `{ default, defaultEngine, agents: [{ name, engine: 'legacy'|'eve', description,
suggestions, model }] }` (`model`: what a legacy profile runs on, by its `capability`, `getLLMModel(profile)`; also in each row of
`/chats`. Null for eve, which names it with each request); eve does not describe its agents, so an eve agent shows only what `EVE_AGENTS` declares next to its URL (`{"monitor": {"url": "…", "description": "…", "suggestions": ["…"]}}`; a plain URL string is still valid and declares nothing: `parseEveAgentsConfig`, `test-eve-agents-config.js`). An agent is
identified by `engine + name`, the two namespaces being separate. `default` is `CHAT_DEFAULT_AGENT`; one that matches no
agent falls back to the first with a warning. `POST /api/chat/chats` resolves the engine from the agent
(`chatAgents.choose`): `{ engine:'eve', agent? }` → eve (the eve default when no agent), `{ agentProfile }` → ANY legacy
profile (what the evaluator sends, planner ones included), `{ agent }` alone → whichever engine the list says (legacy wins
a name in both; the server warns), nothing → legacy on the default profile. **Nothing named never means
`CHAT_DEFAULT_AGENT`**: the panel preselects it and sends the agent explicitly; a caller that names none (MCP, evaluator)
keeps getting a legacy chat. Refusals are `ChatAgentError` → 400 with the list of agents that do exist.

**The engine of a chat** (`models/chat/chatEngines.js`, test `test-chat-engines.js`). Two engines behind ONE port:
`name`, `isReady()`/`status()`, `processMessage`, `respondToInput`, `getPendingApprovals`, `cancel`. `legacyEngine` and
`eveEngine` are adapters over the orchestrators, which stay as they are: the only difference they hide is the approval
answer (legacy `respondToApproval(chatId, responses, { responderPrincipalId })`, eve `respondToInput(chatId, responses)`,
the operator not recorded) and readiness (legacy is its LLM provider and answers 503 with `status()`, eve is never "not
ready": a connection problem comes with the message). `chatEngines.engineOf(chatId)` is the metadata's `engine` (set
at creation), else legacy: a chat with no id or row, or one that names an engine this server does not have, is legacy.
The handlers of `controllers/chat.js` ask it and call the port, so none branches on the engine; **a third engine is
one adapter and one entry in `chatEngines`**. An adapter looks the method up on the orchestrator at each call (they
are stateful singletons and the tests replace their methods). Creating a chat (`createChat`, which writes the engine
into the metadata), history, usage, rename, fork and the subagent listing are NOT behind the port: they are the
chat store, shared by both engines.

Not implemented yet: text streaming (deltas), activity after a page reload, free-text questions, waking a
child's reader when the parent sends it a second message (`child.sent`: the reader stops when the child's
turn ends). A subagent shows as `call.requested` (capability `kind:"agent"`) + `task.started` (+
`child.opened` when it opens a session).

Fixtures (`test/fixtures/eve/`, loaded through `test/helpers/eveStream.js`, which feeds them to the same
`createLineReader`): `turn-tools` and `turn-followup` are real eve 1.21 captures; the `*.synthetic` ones
(approvals, subagent, child) are written from eve 1.21's types and its approval code.

**MCP Reconnection System:**
The MCP client implements automatic reconnection:

- Detects disconnections from server restart or network issues (`isConnectionError`: codes and messages of a dropped link only — a tool answering "session not found" or the SDK's own `-32001` timeout is an answer, not a dead link)
- Exponential backoff: 2s, 4s, 8s, 16s, 32s (configurable)
- Max 5 reconnection attempts (configurable)
- **The boot connects with `connectWithRetry`**: an MCP server that is not up yet is retried in the background instead of leaving the chat without tools until a restart
- **`executeTool` retries ONCE** after a reconnect (`attempt`): `connect()` resets the attempts counter on success, so the counter never stopped a server that accepts the connection and drops the call. A tool in `TOOL_APPROVAL_REQUIRED` goes with `retry: false`: the link may have died AFTER the server ran it and the approval covers one execution
- `mcpClient.state` is `ready` | `degraded` (down, still trying) | `failed` (attempts spent). `MessageOrchestrator.status()` gives `{ llm, mcp }`; the 503 of `POST /chat` carries it. A turn that starts without the tool server (`_warnIfNoToolServer`) tells the operator (`emitAssistantNotice`, `status: 'warning'`, not persisted) and calls `recover()`, which gives a `failed` client a new round in the background
- A handler whose `initialize()` fails is created again with backoff (5 s → 60 s) instead of leaving `llmHandler` null
- Manual reconnect/reset via `mcpClient.reconnect()` and `mcpClient.resetReconnectAttempts()`

**Deadlines and the chat's run record** (`chat.js`, `runRecord.js`, `chatHistoryManager.js`):

- One request to the provider is bounded by `LLM_REQUEST_TIMEOUT_MS` (default 5 min; the OpenAI-compatible handler keeps its own, longer one) and a whole turn — every request and tool of its loop — by `CHAT_TURN_DEADLINE_MS` (default 10 min, `0` = none). The deadline is a cancellation with a reason: it aborts the same signal Stop uses, the existing cleanup closes the open tool calls and drops the session, and the lock is released by the usual path (`_registerTurn`). A turn parked on an approval has released already, so waiting for a person never trips it
- `addMessage` throws when a **tool item** (`function_call`, `tool_call`, `function_call_output`) cannot be stored, so the turn fails; for plain text it only logs. Shown but not stored, a tool call leaves the history with a call nobody answered after a restart and providers reject that
- `allowedTools` (`allowedTools.js`): `{mode: 'all'|'none'|'restricted', tools}` in code; what is STORED (agent frontmatter, `Chat.metadata`, a parked approval's `resumeContext`) stays `null` = nothing said, `[]` = none, a list. A bare `null` passed to `TurnContext.build` means "no override" (the agent's list); to force every tool pass `allTools()`. A name the MCP server does not offer is a warning
- Each LLM request stores `latencyMs` and `promptHash` in `ChatUsage` (first 12 hex of the sha256 of the system prompt the chat SENT: the one stored in the conversation, which wins over a later edit of the `.md`); each tool call stores a `ChatToolRun` row (`status` ok | error | denied | cancelled, `durationMs`, `errorType` connection | timeout | tool | denied | cancelled). Both come back in `GET /chats/:id/usage` (`requests[].latencyMs`, `tools[]`)
- When a subagent's result carries a `missionPlanId`, `injectSubAgentResponse` stamps the plan (`MissionPlan.provenance`: `{ chatId, turnId, agent, promptHash }`, the newest request of that chat); a Mission reaches it through `planId`
- Every line of a turn's requests and tools goes through `chatLogger.child({ chatId, turnId })`: the console shows the ids short, the log file whole
- Deleting a chat for good also deletes its `ChatToolApproval` and `ChatToolRun` (no FK; an orphan pending approval would be resumed into a chat that is gone). `ChatInputAudit` stays on purpose

## Important Patterns and Conventions

### EventBus Safety

Always use safe methods to prevent crashes:

```javascript
// Good
eventBus.emitSafe('POSITION_UPDATED', data);
eventBus.onSafe('POSITION_UPDATED', handler);

// Avoid (no error handling)
eventBus.emit('POSITION_UPDATED', data);
```

### State Machine Updates

When modifying mission flow, check all of:

1. State machine definition (`models/mission/missionSM.js` / `missionExecutionSM.js`)
2. Command handlers in `models/commands/commands.js`
3. The dispatcher's readiness rules (`models/mission/taskDispatcher.js`) and the launch in `models/mission/mission.js` (`_launch`, `commandMissionManual`)
4. Every task must end in a terminal status on every path (success, failure, cancel, restart): a task left in `init` of a dead mission keeps its device "busy" for new mission requests forever

### ROS Message Handling

When adding new device types:

1. Add a file `config/devices/interfaces/<category>.yaml` (`subscribers`, `services`, and/or `actions`); put any per-category scale/unit/offset on the subscriber entry itself (a NEW param also goes in `schemas/zod/interface.js`)
2. Register a decoder for the `(slot, messageType)` pair in `models/msgDecode.js` (or `ignore(...)` it) — boot validation and `test/devices/test-devices-msg.js` fail on a pair with none
3. If it takes commands: register the command encoder in `models/commands/commandRegistry.js` (by msgType, or by key for a generic msgType) and the message encoder for that msgType in `models/msgEncode.js` (or `passthrough` it) — the boot check and `test/commands/test-command-registry.js` fail otherwise
4. Subscriptions are created automatically — the facade (`ros.js`) resolves the config via `categoryModel` and hands built topics to `models/ros/rosSubscriptions.js`; no per-device code needed

### WebSocket Message Format

```javascript
// Server → Client
wsController.sendMessage({ type: 'positions', positions: {...} });

// Client processing (SocketController.jsx)
dispatch(sessionActions.updatePositions(data.positions));
```

## Device Communication Protocols

**Command routing** (`models/gateways/`): `commandsModel.sendToDevice` picks a gateway by
`device.protocol` (a missing protocol means `ros`) and calls `gateway.sendCommand({ device, endpoint,
message })` — `endpoint` (`{ block, key, msgType }`) is already resolved by `commandRegistry`, so the
ROS gateway reads the transport off `endpoint.block` instead of guessing. One gateway per protocol (`rosGateway`, `flatbufferGateway`, `mqttGateway`, `mavlinkGateway`),
registered in `gateways/index.js`; the caller never branches on the protocol. A new protocol is a
new gateway plus an entry in `DEVICE_PROTOCOL` (`schemas/zod/devices.js`) — `test/protocols/test-gateways.js`
fails if the two drift apart. Gateways resolve their controller/server when a command is SENT, not
at registration: `controllers/ros.js` reaches `commands.js` through its imports, so a default
evaluated at registration hits a circular-import TDZ.

**Protocol vs message format.** The PROTOCOLS are four (`ros`, `mqtt`, `robofleet`, `mavlink`): each
needs its own software on the robot and its own gateway here, and `device.protocol` picks it. A
CATEGORY only says which MESSAGE FORMAT it speaks, derived from its `messageType`s
(`categoryModel.messageFormatOf`): `mavlink` (`mavlink/<MSG>`, carried only by mavlink) or `ros_msg`
(carried by ros, mqtt and robofleet alike). `GET /api/category?protocol=` lists the categories the
protocol can carry (no param: all, as before); `POST`/`PUT /api/devices` refuse a category the protocol
cannot carry, a mavlink device without `attributes.systemId`, or one whose `systemId` another mavlink device already has (`categoryModel.deviceProblem` + `systemIdTaken`, in the controller
because zod schemas do not import models; a `PUT` is checked on the device it leaves, stored + partial).
`GET /api/server/protocol` returns the four as `{ name, enabled }`: the device form greys out the
ones this server does not run. The server state on the WS carries `mqttState` only when MQTT is
enabled (`controllers/websocket.js` `serverState()`).

**Per-device attributes** (`Device.attributes`, JSON): settings specific to each robot that depend on
something else about it (mavlink: `{ systemId }`; ros: `slow`; every protocol: `capabilities`, the on-board radio's `radioIp` /
`radioMac` and the onboard computer's `companionIp`, which feed the link quality below). They are declared as GROUPS in `ATTRIBUTE_GROUPS`
(`schemas/zod/devices.js`): `appliesTo({protocol, category, attributes})` says when a group applies and `shape`
(zod fields) which keys it adds, so a parameter can depend on the protocol, the category or another attribute's
value. A device's attributes are the strict union of the groups that apply to it (an unknown key is a 400, path
`['attributes', ...]`; two groups declaring one key for the same device throw). A new per-robot parameter is a
new group there, no new column. `validateDevice` coerces them on create; on `PUT` the controller validates the
attributes of the device it leaves: stored keys no group applies to any more are DROPPED (`pruneAttributes`,
e.g. mavlink's after a protocol change) and the ones sent are merged on top. They are public (`publicFields`):
never put a secret in them. The client form still hardcodes the mavlink field (`DeviceIdentityEditor`).
**A device has no `ip`, `user` or `pwd`**: the address of a camera's stream is `camera[].host` (required unless
the camera is `Websocket`; `camera.js` builds the RTSP URL from it, the client's `CameraDevice` uses it for
`WebRTC_env`), and the file-download credentials are in `files[].url`. Migration:
`common/migrations/deviceCameraHost.js`.
**An armed or flying device is not removed**: `DELETE /api/devices/:id` answers 409 when `flightHoldReason(position.attributes)`
(`models/vehicleStates.js`: `armState` ARMED, or `flightPhase` TAKEOFF / IN_AIR / LANDING) says so. Only while the device is
ONLINE: an OFFLINE one sends nothing, so its cached state is stale and must not trap its removal. UNKNOWN or no telemetry
makes no claim. The client mirrors the rule (`flightHoldReason` in `common/util/vehicleState.js`) only to disable the
button; the server is the one that refuses (`test/devices/test-device-delete-guard.js`).
`getBySystemId` filters in JS because JSON paths in a WHERE differ per dialect. Migration from the old
`systemId` column: `common/migrations/deviceAttributes.js` (native `DROP COLUMN`, idempotent).

**ROS Protocol** (`protocol: 'ros'`):

- Requires ROS bridge running on `ws://127.0.0.1:9090`
- Launch: `roslaunch aerialcore_gui connect_uas.launch`
- Topics auto-subscribed based on device category

**Aerostack2** (interface `aerostack2`, protocol `ros`; tests `test-aerostack2-encode.js`, `test-aerostack2-link.js`).
The GCS speaks `as2_msgs/msg/MissionUpdate` to Aerostack2's own mission interpreter; there is no node of ours in between.
Flown in PX4 SITL, also from ground higher than the origin; what is left to try is in `TODO.md`. Needs its adapter in the drone's namespace
(`/<device>/mission_update`, `/<device>/mission_status`) and `as2_msgs` on the rosbridge side.

- `missionEncodeAerostack2.js` (pure) makes the plan: takeoff, one `go_to_gps` per waypoint, the end. The robot measures
  a waypoint from its map's origin and a takeoff from where it stands, so the encoder adds the `z` of the ground: no fresh
  local pose, no mission. **Ground away from the origin's height needs our fix in `takeoff_plugin_position`** (the
  original compares the height asked with the absolute `z`): the GCS cannot tell whether the drone has it. Home = a `go_to` to the last takeoff, not its `rtl` (origin).
- **A number python expects as a float must travel as `5.0`, and a malformed plan kills the interpreter**: only `planJson`
  writes it. A STOP naming an unknown id kills it too, so the link names only ids it saw running.
- A topic answers nothing, so `aerostack2Link.js` (`CONVERSATIONS` in `commands.js`, `start()` from `server.js`) sends each
  order and waits for the telemetry; no confirmation in time = error, never a retry. LOAD, then EXECUTE with the whole
  plan and the same id, encoded again from where the drone stands. EXECUTE arms and takes off with no checks: the
  preflight is the only barrier.
- **`mission_status` alone is not believed**: it counts as done an item its behaviour refused (a failed takeoff "ends" the
  plan in 2 s). Each item is also checked against pose, GPS and platform state; finished = all done AND all seen.
  Stopped from outside, another plan, EMERGENCY, a silent interpreter, a takeoff that never armed = the task fails. An
  item skipped or that never starts also gets a STOP (`_canStop`: our plan, in the air, not taking off nor about to
  land): the drone hovers and the task fails once that is confirmed or timed out. Any other failure sends nothing.
- Stop, land and return home are refused during a takeoff or a landing: cutting one puts the platform in EMERGENCY, which
  takes no orders, landing included, until its node restarts (the way out is the autopilot).
- Not offered on purpose: Arm (EXECUTE does), Disarm (its platform says disarmed even if PX4 refuses), Hold (= pause), a
  takeoff alone, killing the motors. After a restart in flight the GCS does not know the plan's id: only Land works.
- **`altitude_datum: ellipsoid`** on a `position` subscriber: that altitude is not over the sea. It goes to
  `attributes.altitudeDatum`, the client labels it, and the relief and the obstacle assistance take it as unknown.
- A mission profile may carry `defaults` (`mission_schema.yaml`), its own default of a param: here `mode_yaw` 1, keep the
  yaw, because Aerostack2's yaw controller has no rate limit.

**FlatBuffer Protocol** (`protocol: 'robofleet'`):

- Direct WebSocket connection to fleet
- Binary encoding for bandwidth efficiency
- Used for non-ROS devices or optimized deployments
- robofleet carries ROS messages packed in Flatbuffers generated from the same `.msg`/`.srv`
  (`fbmsglib`, e.g. `fb.aerialcore_common.ConfigMissionRequest`). So `fbEncode.js` receives the ROS
  message already encoded by `msgEncode` and only PACKS it (rosbridge's `{ data: [...] }` arrays become
  plain vectors). Only `configure_mission` with the ROS1 ConfigMission structure and `command_mission`
  (`std_srvs/SetBool`) have a schema; another mission type (ROS2 LoadMission, PSDK) is rejected with an
  error instead of packed as ConfigMission. The robofleet topics keep their own names
  (`/<uav>/configureMission`, `/<uav>/commandMission`), independent of the devices_msg keys. Not
  verified against a real robofleet device.

**MQTT Protocol** (`protocol: 'mqtt'`, opt-in with `MQTT_CONNECTION=true`, broker at `MQTT_URL`, default `mqtt://127.0.0.1:1883`):

- `models/mqtt/MqttServer.js` (started from `server.js` via `initMqttServer`), mirror of `FlatbufferServer`. Decisions and drone-side design: `docs/decisions/mqtt.md`; open items in `TODO.md`.
- Topic contract lives ONLY in `models/mqtt/mqttTopics.js`: `muav/<device>/pub/<slot>` (telemetry), `muav/<device>/srv/<name>/{request,response}` (service calls), `muav/<device>/cmd/<key>` (a ROS topic the GCS publishes on the drone), `muav/<device>/status` (retained presence, plain `online`/`offline`). `<slot>` / `<name>` / `<key>` are the keys of `subscribers` / `services` / `publishers` in `devices_msg.yaml`.
- Telemetry reuses `decodeMsg` unchanged: the drone publishes the same JSON shape rosbridge does. A payload with bare `NaN`/`Infinity` is parsed with those as `null` instead of being dropped.
- Service calls are enveloped (`{id, ts, ttlMs, request, nan?}` → `{id, success, response, error}`) and correlated by `id`; the drone answers `error: "expired"` to one older than `ttlMs`. Unlike robofleet, `sendCommand` resolves only when the drone answers or the GCS timeout fires. `envelope.success=false` means the CALL failed; the service's own verdict (`response.success || response.result`) stays inside `response`.
- **Publishers are bridged too** (`sendCommand` takes `block`, which the gateway reads off the endpoint): PX4's `vehicle_command` is a `publishers` entry, so without this a Gimbal/Arm/Takeoff over MQTT never left the GCS. A publish goes out as `{id, ts, ttlMs, message}` on `cmd/<key>`, QoS 1, not retained, and is fire-and-forget: `success` means the broker took it (a drone does not answer a publish; what it did is in its telemetry, `vehicle_command_ack`), an error if the broker does not ack within the timeout. **`ttlMs`** (`commandTtlMs`, 5 s) is how long it stays valid: the broker can hold a command for a drone that is away, and an Arm or a Takeoff must never run when it comes back, so the drone drops one with `now - ts > ttlMs` (needs synchronized clocks). Actions on an `mqtt` device still answer a warning.
- **NaN in a message** (PX4 reads NaN as "unset": the gimbal rates go as NaN, a finite 0 does not move it) cannot be JSON, and the bare token breaks a strict parser (nlohmann rejects it, Python accepts it). The envelope stays standard JSON: the field goes as `null` and `nan` lists its path as a JSON Pointer (`["/param3", "/param4"]`, `models/mqtt/mqttEnvelope.js`); the drone's bridge sets them to NaN after parsing. Services get the same `nan` on their `request`. Drone side: the service bridge (`bridge.srv`) exists in the `mqtt_client` fork but does not check `ts`/`ttlMs` nor read `nan` yet, and the publisher bridge (`cmd/<key>`) is not written (`TODO.md` › `mqtt_client`).
- Tests: `test/protocols/test-mqtt-server.js` runs against a fake client (no broker).

**MAVLink Protocol** (`protocol: 'mavlink'`, opt-in with `MAVLINK_CONNECTION=true`, links in `MAVLINK_LINKS`, default `udp:0.0.0.0:14550`). PX4 and ArduCopter on `node-mavlink` (pinned: its traps below were measured on 2.3.0). Decisions and SITL results: `docs/decisions/mavlink.md` — read its "Resultados F0" and "Estado Fn" before changing anything here; open items in `TODO.md`.

- `models/mavlink/`: `links.js` (UDP listens, one parser per remote `address:port`; TCP connects; serial not yet), `MavlinkServer.js`, `mavlinkMessages.js` (registry, GCS identity 255/190, builders). Started from `server.js` via `initMavlinkServer`.
- **A vehicle is its `device.attributes.systemId`** (1..254), on ANY link: the route back is learned from the autopilot HEARTBEAT (`autopilot != INVALID`, `type != GCS`; components and other GCS are ignored). Presence from that heartbeat (offline after 5 s); `device.status` still comes from positions (`DeviceHealthMonitor`). The GCS heartbeats at 1 Hz; PX4 answers TEMPORARILY_REJECTED to commands until it heard it for ~1 s, so commands wait for that. **One vehicle, one device, one protocol**: the same PX4 must not be registered twice (a `px4_ros2` device over ROS 2 AND a `mavlink` one): both would command it (two arms, two missions, the last one wins) and both would show its telemetry. Nothing stops it at registration: a ROS device has no `systemId` attribute to compare with (its `system_id` only shows up in telemetry, `VehicleStatus`). Pick the protocol per vehicle; to move one, delete the old device first.
- **node-mavlink traps** (they fail silently, the ACK still says ACCEPTED): the header is `sysid`/`compid` (no `srcSystem`); in `CommandLong`/`CommandInt` the params AND x/y/z are `_param1.._param7` (`msg.param1 = …` sends 0; PX4 once got lat 0, lon 0) — only `commandLong`/`commandInt`/`missionItemInt` in `mavlinkMessages.js` build them, and every new command gets a serialize→parse round-trip test; `AUTOPILOT_VERSION` is in the `standard` dialect.
- **Telemetry**: categories `px4_mavlink` / `ardupilot_mavlink` declare `subscribers` with `messageType: 'mavlink/<MSG>'` (no `name:`); the plain view (`toPlain`: spec field names, wire integers, BigInt made JSON-safe) goes to rawTap, the watchdog and `decodeMsg`. `rate_hz` on a subscriber is a stream asked with SET_MESSAGE_INTERVAL when the vehicle comes online and again while missing: ArduPilot sends NO telemetry until asked, PX4 sends position at ~50 Hz. The firmware is a fact of the HEARTBEAT (`mavlinkFlightMode({autopilot, type, customMode})`, never the category name). `home_position` follows HOME_POSITION: both firmwares move home on every arming.
- **Commands**: the endpoint msgType is the dialect (`mavlink/PX4_COMMAND`, `mavlink/ARDUPILOT_COMMAND`, `models/commands/mavlinkCommand.js`, registered by `(key, msgType)`); the server refuses to send when the heartbeat reports another autopilot. Same number, different meaning: NAV_TAKEOFF altitude is AMSL on PX4 (it ignores the COMMAND_INT frame) and relative on ArduCopter (only GLOBAL_RELATIVE_ALT, else DENIED); PX4 reads the DO_REPOSITION yaw in RADIANS, ArduCopter ignores it (a CONDITION_YAW follows). Anything with lat/lon goes as COMMAND_INT. **Hold/Pause/Stop on ArduCopter is BRAKE, never LOITER**: LOITER follows the throttle stick and with no RC it descends to the ground. ACCEPTED = taken, not finished; a refusal carries the STATUSTEXT reason (chunks glued by `id`).
- **Missions**: `configure_mission` with `mavlink/PX4_MISSION` / `mavlink/ARDUPILOT_MISSION` (family `MAVLINK_SYMBOLS`, profile `mavlink`); `missionEncodeMavlink.js` builds the items (the frame follows the task's `altitude_ref`: relative, the default and what every mission is today (editor and planner) → `MAV_FRAME_GLOBAL_RELATIVE_ALT`, over the home the autopilot holds; `amsl` → `MAV_FRAME_GLOBAL`. A relative height sent as AMSL put the takeoff at 5 m above sea level, which PX4 refused and ArduPilot would have flown below the ground; the client's `RuteConvert` must keep the field (`test-mission-convert-client.js`). ArduPilot home placeholder at seq 0, no NaN where `AP_Mission::sanity_check_params` refuses it) and `wpSeqs`, the seq of each waypoint — the extra items (speed, gimbal, camera) must not count, MISSION_ITEM_REACHED becomes `wp_reached` = index + 1 through it, and it is reset to 0 on every load. The GCS detects the end itself (last waypoint; plus disarmed for RTL/land) and calls `deviceFinishMission`. Two PX4 traps: an upload with no item flagged `current` resumes at the cursor of the PREVIOUS mission (`mission_base.cpp` clamps the old seq), so a mission after one that ended is "finished" on start and never takes off — item 0 is always flagged `current` on PX4; and PX4's MISSION_ITEM_REACHED carries the cursor after the no-position items that follow the waypoint (`set_mission_item_reached`), so a seq maps to the waypoint whose group `[wpSeq, next wpSeq)` contains it (ArduPilot reports the exact seq). Flown end to end on both: PX4 → ArduCopter task graph. **VTOL (PX4)**: the takeoff stays `NAV_TAKEOFF` (PX4 stays multicopter); the waypoint action `vtol_transition` (to FW / to MC) → `DO_VTOL_TRANSITION` after that waypoint; auto landing → `NAV_VTOL_LAND`. The device model's `vehicleType` reaches the encoder as `task.vehicle_type` (`sendToDevice` → encoder context → `missionTaskForDevice`), and a transition on anything that is not a VTOL is refused. PX4's VTOL airframes (SITL too) set `MIS_TKO_LAND_REQ=2`: a mission not ending in a landing is rejected, an RTL does not count. Flown in SITL (`gz_standard_vtol`) by `pnpm test:e2e:vtol` (`test/e2e/test-vtol-mission-sitl.js`: needs the SITL on the ground, the server on :4000 and a `standard_vtol` device; sends ReturnHome/Land on failure and keeps the ULog). A fixed wing needs legs of hundreds of meters: a transition before a 10 m leg never completes. **PX4 judges the mission AFTER it ACKs the upload**, and its only public verdict is `MISSION_CURRENT.mission_state` (`!mission_result.valid` → `NO_MISSION`, even with items loaded): an invalid mission that is armed on makes PX4 refuse the mode and disarm by itself. So `_uploadMission` does not resolve `success` on the ACK: `_awaitMissionVerdict` asks for MISSION_CURRENT (`REQUEST_MESSAGE`) and polls up to `MISSION_VERDICT_POLLS` × 100 ms (2.5 s); `NOT_STARTED`/`ACTIVE`/… = valid, `NO_MISSION` at the end of the window = error (with the STATUSTEXT) and nothing is loaded, so the dispatcher fails the task and never arms. A `NO_MISSION` before that is NOT conclusive (the navigator may not have re-checked yet), and `UNKNOWN` or silence (an old PX4, ArduPilot: skipped) is "no verdict" → loads with a warning, never a refusal. Only a MISSION_CURRENT received after the ACK counts.
- Tests: `test/protocols/test-mavlink.js` with real packets (`test/helpers/mavlinkPackets.js`, no SITL), `test/devices/test-device-protocol.js`.

## Element Type Catalog (`/api/markers/types`)

Sistema dinámico para registrar tipos de elementos de inspección (torres eléctricas, aerogeneradores, estructuras custom, etc.) en la tabla `ElementTypes`. Cada tipo puede tener un ícono 2D para el mapa, un modelo 3D (`.glb`/`.gltf`) para la vista de escena y una definición semántica/paramétrica (`definition.yaml`).

- **Clave fija (`key`) vs. `id` vs. `name`**:
  - `id` es el autoincrement PK que usan los items (`typeId`) y las URLs (`/api/markers/types/:id/...`).
  - `key` es una columna `UNIQUE` inmutable en formato slug (`wind-turbine`, `goliath-crane`) que nombra la carpeta de assets (`<key>/`, sin número). En tipos nuevos del usuario se genera con `slugify(name)` y, si colisiona con otra fila o carpeta en disco, añade sufijo (`wind-turbine-2`, ...).
  - `name` es el nombre visible, `UNIQUE` y editable desde la UI; se guarda normalizado (`normalizeTypeName`, `schemas/zod/markers.js`): sin espacios al inicio ni al final y cada tramo de espacios intermedios como UN guion (`Wind Turbine` → `Wind-Turbine`; vacío = 400). Renombrar un tipo nunca renombra su carpeta. El nombre se compara por igualdad fuera de la GCS (sandbox del planner, claves de `PLAN`). El cliente busca la torre por `POWER_TOWER_TYPE_NAME` (`useMarkerTypes.js`); `inspectionTargets` compara el tipo sin espacios ni guiones.

### Dos carpetas (`models/markers/elementTypeStore.js`, mismo patrón que `deviceModelStore.js`)

- **De fábrica (`isCustom: false`)**: `server/config/element-types/<key>/`, versionados en git (`goliath-crane`, `offshore-wind-turbine`, `power-tower`, `solar-panel`, `wind-turbine`). Cada carpeta lleva su `type.yaml` (`name`, `description`, `color`, `attributes`) junto a sus assets (`icon.*`, `model.*`, `definition.*`).
  - **Seed al arrancar** (`models/markers/elementTypeSeed.js`, llamado desde `common/sequelize.js`): inserta por `key` cualquier tipo de fábrica que falte en la DB (con sus URLs de assets según los archivos presentes en disco) y **nunca pisa** filas existentes para respetar cambios hechos desde la UI. Si una misma `key` aparece en `config/` y en `data/`, se avisa al arrancar y gana la de fábrica.
  - **Edición y borrado**: en desarrollo (opción A) editar un tipo de fábrica desde la UI escribe en `config/element-types/<key>/` (incluyendo `type.yaml`). Borrar un tipo de fábrica está prohibido (`409 BUILTIN_DELETE_FORBIDDEN`): se volvería a insertar al reiniciar.
  - **`ELEMENT_TYPES_EDIT_BUILTIN`** (`config.js`; por defecto `true`, `false` con `NODE_ENV=production`; la variable manda en los dos sentidos): apagado, un tipo de fábrica no se edita: `PUT /types/:id` y las subidas de ícono, modelo y definición responden `403 BUILTIN_EDIT_FORBIDDEN` (las subidas, antes de que multer escriba: `requireEditableType` en la ruta; `update` y `ensureAssetDir` del modelo lo vuelven a comprobar). Duplicar y editar los tipos propios siguen igual. `GET /types` trae `editable` en cada tipo (calculado, no se guarda) y el Edit de la lista del cliente se desactiva con él. `getById` no lo trae.
- **Del usuario (`isCustom: true`)**: `server/data/element-types/<key>/`, ignorados por git (`server/data/*`). Solo guardan assets; sus metadatos viven en SQLite. Al borrar el tipo se elimina la fila y su carpeta.
- **Duplicar**: `POST /api/markers/types/:id/duplicate` con `{ name }` copia la fila y sus assets (sin `type.yaml`) a un tipo nuevo del usuario (`isCustom: true`) con nueva `key` generada. Es la forma de crear variantes sin tocar los de fábrica.
- **Migración**: `common/migrations/elementTypeCatalog.js` (idempotente, antes de `sequelize.sync()`) añade `key` + índices `UNIQUE` en `key`/`name`, mueve carpetas heredadas `data/element-types/<id>-<slug>/` a `config/<key>/` o `data/<key>/` y genera `type.yaml` si falta. `common/migrations/elementTypeNames.js` normaliza nombres antiguos.

### Endpoints disponibles

| Método | Ruta                                     | Descripción                                                  |
| ------ | ---------------------------------------- | ------------------------------------------------------------ |
| GET    | `/api/markers/types`                     | Lista todos los tipos (fábrica + usuario)                    |
| GET    | `/api/markers/types/:id`                 | Devuelve un tipo por `id`                                    |
| POST   | `/api/markers/types`                     | Crea un tipo del usuario (`isCustom: true`, genera `key`; 409 si `name` existe) |
| POST   | `/api/markers/types/:id/duplicate`       | Duplica un tipo y sus assets a uno del usuario con `{ name }` (409 si `name` existe) |
| PUT    | `/api/markers/types/:id`                 | Actualiza metadatos (`key` e `isCustom` inmutables; 409 si `name` existe) |
| DELETE | `/api/markers/types/:id`                 | Elimina un tipo del usuario y sus assets (`409` en tipos de fábrica) |
| GET    | `/api/markers/types/:id/icon`            | Sirve el ícono (`icon.png\|svg\|jpg`)                        |
| POST   | `/api/markers/types/:id/icon`            | Sube/reemplaza el ícono                                      |
| GET    | `/api/markers/types/:id/model`           | Sirve el modelo 3D (`model.glb\|gltf`)                       |
| POST   | `/api/markers/types/:id/model`           | Sube/reemplaza el modelo 3D                                  |
| GET    | `/api/markers/types/:id/definition`      | Sirve la definición YAML (`definition.yaml\|yml`)            |
| GET    | `/api/markers/types/:id/definition/evaluated` | La definición evaluada UNA vez por tipo (`evaluateDefinition`): JSON con cada expresión como número y las anclas expandidas; el estado queda como forma lineal `{state, scale, offset, azim_front}` para que el planner lo resuelva por instancia. `format` pasa de `insem/<v>` a `insem-evaluated/<v>`. 422 si el archivo guardado no evalúa (una expresión que usa el estado, un `format` que no es `insem/<v>`) |
| POST   | `/api/markers/types/:id/definition`      | Valida y sube `definition.yaml` (400 si es un documento evaluado, `insem-evaluated/`: se guarda la fuente) |
| POST   | `/api/markers/types/:id/definition/model`| Resuelve la definición a árbol de links/geometrías para preview 3D |
| POST   | `/api/markers/definitions/evaluate`      | Dry run de `.../definition/evaluated` sobre una definición NO guardada: `{content}` → el mismo `evaluateDefinition`, no guarda nada. 200 con el documento evaluado, 422 `{error, link, expression}` si no evalúa (también YAML inválido), 400 sin `content`. Lo usa el agente `modeler` de `gcs_eevee_assistant` antes de proponer un tipo |

### La definición: un solo evaluador

La GCS es el único evaluador de expresiones de un `definition.yaml` (`docs/insem/schema-plan.md` › 8, en la raíz de
`llm_planner_gcs`). El estado de una instancia y su `azimFront` NO entran en ninguna expresión: solo a través de la
forma lineal `{state, scale?, offset?, azim_front?}` = `offset + scale·estado (+ azim_front)`, que se reconoce por
estructura (un mapa con `state`). `definitionResolver.js` la entiende en los dos caminos por instancia (vista previa
y joints de la escena 3D) y `evaluateDefinition` evalúa el documento por tipo, dejándola con `scale`/`offset`
numéricos. Los definitions de fábrica ya están escritos así (joints de estado de los aerogeneradores, carros y ganchos
de la grúa) y `test/markers/test-definition-evaluate.js` falla si alguno deja de evaluar por tipo. Un definition del usuario
que todavía use el estado dentro de una expresión sigue funcionando en la vista previa y la escena, pero el endpoint
`evaluated` le responde 422 nombrando la clave.

### Archivos relevantes

- `server/models/markers/` — lógica de negocio del catálogo: `elementTypes.js`, `elementTypeStore.js`, `elementTypeSeed.js`, `definitionResolver.js`, `elementGroups.js`, `elementItems.js`, `bases.js`, `assignments.js`, `inspectionTargets.js`, `markers.js`
- `server/controllers/markers/elementTypes.js` — handlers HTTP + Multer
- `server/routes/markers.js` — definición de rutas `/api/markers/*`
- `server/schemas/database/elementType.model.js` y `server/schemas/zod/markers.js` — modelo Sequelize y validación Zod
- `server/common/migrations/elementTypeCatalog.js` y `elementTypeNames.js` — migraciones idempotentes al arrancar
- `server/config/element-types/<key>/` — tipos de fábrica (`type.yaml` + assets, versionados)
- `server/data/element-types/<key>/` — assets de tipos del usuario (gitignored)

---

## Configuration Files

**Server Configuration** (`server/.env`, all read through `config/config.js` — that file is the SSOT, check it before assuming a var name):

- `PORT`: Server port (default 4000)
- `ROS_CONNECTION`: Enable/disable ROS bridge (default true)
- `FB_CONNECTION`: Enable/disable FlatBuffer protocol (default true)
- `MQTT_CONNECTION`: Enable the MQTT device protocol (default **false**, needs a broker) / `MQTT_URL`: broker URL (default `mqtt://127.0.0.1:1883`)
- `MAVLINK_CONNECTION`: Enable the MAVLink device protocol (default **false**) / `MAVLINK_LINKS`: comma-separated `udp:<bind host>:<port>` (listen) or `tcp:<host>:<port>` (connect), default `udp:0.0.0.0:14550`. Only one process can bind the UDP port (no `reuseAddr`: a second GCS would silently split the datagrams)
- `ROS_URL`: ROS bridge WS URL (default `ws://127.0.0.1:9090`)
- `ROS_LAZY_SUBSCRIBE`: subscribe a ROS device only once its topics exist in the ROS graph (default **true**, opt-out `'false'`) / `ROS_DISCOVERY_INTERVAL_MS`: how often pending devices are looked at (default 10000)
- `DB` / `DB_TYPE` / `DB_HOST` / `DB_USER` / `DB_PASSWORD` / `DB_NAME` / `DB_PORT`: enable + connect to an external DB (unset `DB` → local SQLite)
- `DB_STORAGE`: local SQLite file (default `server/data/sequelize.sqlite`). `pnpm test` runs with `DB=false DB_STORAGE=:memory: TERRAIN_PROVIDER=none` so tests never open — or run startup migrations on — the real database. Tests that need catalog data read the git-tracked files under `data/`, not DB rows.
- `LOG_FILES`: `'false'` keeps the logger on the console only (no `logs/*.log`). Opt-out, read straight from `process.env` by `common/logger.js` (like `LOG_LEVEL`); `pnpm test` sets it so tests never write into the server's real logs. `LOG_DIR`: where the files go (default `server/logs`); `test/infra/test-logger.js` points it at a temp dir. Files rotate under fixed names (`tailable`: `<name>.log` is always the live one, then `<name>1..N-1`)
- `STREAM_SERVER`: Enable/disable video streaming (MediaMTX)
- `LLM`: Enable/disable chat features
- `LLM_PROVIDER`: `openai` | `gemini` | `anthropic`/`claude` | `ollama` | `llamacpp` | `openai-compatible` (default `openai`)
- `LLM_MODEL`: optional model id override; empty uses the provider default
- `LLM_OLLAMA_BASE_URL` / `LLM_LLAMACPP_BASE_URL` / `LLM_COMPATIBLE_BASE_URL`: Chat Completions endpoint (`/v1` appended if missing). The endpoint comes from these and ONLY these — the `LLM_*_API_KEY` vars are tokens, left empty for local servers. A URL found in a key var aborts startup with a message telling you which var to move it to.
- `LLM_COMPATIBLE_VISION`: `'true'` when the model behind Ollama / llama.cpp / openai-compatible is a VLM (default off: a text-only model answers 400 to an `image_url`). On: a tool's photo (e.g. `download_device_camera_image`) goes as a user `image_url` message after the `tool` messages and the chat attachments are converted to `image_url` parts. Off: the photo is replaced by a text notice. In every handler the photo never travels as base64 text and only the last `MAX_HISTORY_IMAGES` (`baseLLMhandler.js`) of the history are resent.
- **Ollama context window**: `num_ctx` CANNOT be set over the OpenAI-compatible endpoint — it is ignored silently. Set `OLLAMA_CONTEXT_LENGTH` on the Ollama server (or bake `PARAMETER num_ctx` into a Modelfile), otherwise long prompts are truncated with no error. The handler logs this warning on every boot.
- **llama.cpp**: start `llama-server` with `--jinja` so tool calling uses a tool-enabled chat template.
- `TOOL_APPROVAL_ENFORCE`: human-in-the-loop gate for flight tools. **Default ON** — set to `'false'` to disable (opt-out, so a missing var never silently removes the gate)
- `TOOL_APPROVAL_REQUIRED`: comma-separated tools that need approval (default `load_mission_to_uav,start_mission,request_mission,resume_mission,abort_mission,resume_task,abort_task,execute_obstacle_manoeuvre,launch_relief,answer_failure_decision`; `pause_*`, `wait_at_obstacle` and `propose_relief` are left out on purpose: they move nothing)
- `TOOL_APPROVAL_TTL_MS` / `TOOL_APPROVAL_SWEEP_INTERVAL_MS`: how long an approval stays answerable (default 5 min) and how often expired ones are swept (default 30s)
- `MCP_ENABLE`: Enable/disable MCP server integration (default false)
- `MCP_TOOL_TIMEOUT_MS`: how long one MCP tool call may run (default 330000). The SDK's own default is 60 s, which cut `wait_seconds` (max 300 s) with `-32001 Request timed out`; keep it above the longest tool
- `LLM_REQUEST_TIMEOUT_MS`: one provider request (OpenAI, Anthropic, Gemini; default 300000) / `CHAT_TURN_DEADLINE_MS`: the whole turn, tool loop included (default 600000, `0` = no deadline)
- `SUBAGENT_TTL_MS`: a subagent still `running` after this long (default 30 min, `0` = never) is given up by `subAgentSweeper`: its parent gets an error result, its own turn is stopped like a Stop (`MessageOrchestrator.cancel`, not awaited so a provider that ignores the abort cannot hold the sweep) and a late result of it is ignored / `SUBAGENT_SWEEP_INTERVAL_MS` (60000)
- `MCP_CONFIG`: JSON configuration for MCP transport (`{"transport":"stdio","url":"http://localhost:3000/mcp"}`)
- `PLANNERS_FILE`: the planners the GCS can ask for a mission (default `config/planning/planners.yaml`, see Mission planners). `PLANNING_SERVER` / `PLANNING_HOST` are NOT read any more (a warning at boot if set). NOT `mip_planner`, which only `llm_mission_evaluator` uses
- `PROCESS_THERMAL_IMG`: enable thermal image post-processing pipeline
- `WS_PING_INTERVAL_MS` / `WS_POSITIONS_INTERVAL_MS` / `WS_STATE_INTERVAL_MS`: client WS timers (heartbeat, position-batch flush, server-state broadcast)
- `DEVICE_CHECK_INTERVAL_MS` / `DEVICE_UPDATE_INTERVAL_MS` / `DEVICE_TIMEOUT_MS`: device health-check cadence and OFFLINE threshold
- `BATTERY_LOW_PERCENT` (default 20) / `BATTERY_LOW_RESET_MARGIN` (5): a `battery_low` Event fires once when a device's battery drops below the limit (reducer in `positionReducers.js`) and re-arms after climbing back to limit + margin. `connection_lost` fires once when a device goes ONLINE → OFFLINE (`DeviceHealthMonitor`: position timeout or the transport's last will). Both are Event types of their own, not a severity: the client maps them (`eventSeverity`, `eventStyle.js`)
- `BATTERY_MIN_TAKEOFF_PERCENT` (default 30): the lowest battery a task may take off with; a device model's `min_takeoff_battery` (%) wins. `missionValidator.batteryProblems` runs BOTH this takeoff floor AND the estimated route energy budget (`flightBudget.taskEnergyBudget`: 3D legs + dwell + return leg for `mode_landing` 1/3 against `battery.flight_time_min` with `RESERVE` 20%), plus any opt-in `wait_for.battery` (or legacy `min_battery`). It is a LAUNCH rule: an ERROR when the task is loaded on the vehicle (`commandsModel.sendToDevice` and `preflight` for roots), only a WARNING while planning (`missionProblems`: Validate, preview). A vehicle already in the air is not checked, and **no reading is not checked either: it fails open** so devices without battery telemetry still fly. "No reading" is `attributes.batteryLevel` null (what the position cache holds until the first sample), absent or not a number; **a 0 IS a reading** and is refused. The operator can take off anyway only through the `?allowLowBattery=true` QUERY on `POST /missions/plans/:id/load`, `POST /missions/plans/:id/launch`, or `POST /missions/schedules/:id/confirm` (for an approval taking off now), never from a JSON body; it is stored in `Mission.allowLowBattery` and passed as the SECOND argument of `sendCommand` for root tasks only (`_loadRoots` and `LoadMissionSM`; dependent tasks are always checked at dispatch time). The automatic flow has no override
- `FAILURE_ASK_TIMEOUT_MS`: how long an `on_failure: ask` waits before it means `continue` (default 120000)
- `FILE_DOWNLOAD_TIMEOUT_MS`: how long a device may take to bring its mission files before it is released without them (default 600000)
- `PREFLIGHT_MAX_DISTANCE_M` (default 50, `0` = not checked): how far a device may be from the first waypoint of its first task to be loaded or commanded
- `MISSION_WAIT_TTL_MS` (default 1800000 = 30 min, `0` = never): how long a loaded mission waits for its command before it is cancelled / `SCHEDULE_TICK_MS` (5000): how often `missionScheduler` looks
- `ALLOW_LAUNCH_AUTOMATIC_MISSION` (default **true**, only `'false'` turns it off): whether a plan may take off without a person confirming it (a request's plan, a schedule with `autoLaunch`) / `SCHEDULE_NOTICE_MS` (300000): how long before a scheduled takeoff the operator is asked to confirm
- `WP_ACCEPTANCE_RADIUS_M`: how close (m) to a waypoint counts as reached in `missionWpTracking` (default 2). A device model's `wp_acceptance_radius` wins: a fixed wing cannot pass within 2 m of a waypoint
- `TELEMETRY_CHECK_INTERVAL_MS` / `TELEMETRY_SLOT_TIMEOUT_MS`: per-slot telemetry watchdog tick (default 2s) and silence threshold (default 5s; per slot: `timeout_s`)
- `RADIO_AP_HOST`: IP of the GCS's Ubiquiti access point, polled over SNMP for each drone's SNR. **Empty (default) = off**. `RADIO_AP_COMMUNITY` (default `public`), `RADIO_SNMP_VERSION` (`1` default, `2c`: the 2018 AirOS 8 answers v1 only), `RADIO_POLL_INTERVAL_MS` (3000), `RADIO_SNMP_TIMEOUT_MS` (2000). See Radio link quality
- `PING_ENABLE`: ping to the onboard computer of every device with `attributes.companionIp` (default **on**, opt-out `'false'`; it needs Linux `ping` on the host) / `PING_INTERVAL_MS` (2000) / `PING_WINDOW`: samples kept per device (20)
- `ELEMENT_TYPES_EDIT_BUILTIN`: whether the factory element types (`config/element-types/`, tracked by git) can be edited from the UI (default: on, off when `NODE_ENV=production`; `true`/`false` decides either way). See Element Type Catalog
- `CHAT_DEFAULT_AGENT`: the agent a NEW chat of the panel starts with, a legacy profile or an eve agent by name (default: the legacy `default` profile; an unknown name falls back to the first agent, with a warning). See "The agents of a chat"
- `MAP_LATITUDE` / `MAP_LONGITUDE` / `MAP_ZOOM`: default map center for the local-origin ENU conversion

**Devices** live in the DB (`Device` model), created from the UI or `POST /api/devices`; there is no device
file. What a device is and how it is talked to: `config/devices/device_models/` and `config/devices/interfaces/`
(see ROS Integration).

How to run the server with its dependencies (Docker, ROS bridge, planner, MCP): `infra/README.md` in `multiuav_gcs/`.

**MCP Server Configuration** (`mcp_server/.aitk/mcp.json`):

- MCP server metadata and configuration
- Debug ports and launch settings
- Tool definitions for AI integration

## Video Streaming

- Server: MediaMTX (configurable in `server/config/mediamtx.yml`)
- Protocols: WebRTC, RTSP, WebSocket
- Device camera array: Multiple cameras per UAV
- Client: Real-time video overlays on map

## Testing Strategy

- Server tests: Node.js built-in test runner (`pnpm test` → `node --test test/*.js`)
- API fixtures: `test/api/json/` holds real request/response payloads (mission plans, MCP tool calls, validation reports) used as golden files
- E2E: `test/e2e/` (run individually, e.g. `pnpm test:e2e:collision` for the LLM collision-avoidance scenario,
  `pnpm test:e2e:vtol` for a VTOL mission flown against PX4 SITL through the GCS manual flow, `pnpm test:e2e:mcp` for
  the MCP client against a live MCP on `:3001`, read-only tools). Anything that needs a live process goes there:
  `pnpm test` runs `test/*.js` and must pass on a machine with nothing else running
- Integration tests: ROS message mocking, WebSocket simulation. The legacy chat turn loop, end to end with a fake
  provider, MCP and history: `test-chat-orchestrator.js` (the per-chat lock, tool errors, a dropped MCP link, a tool call
  that cannot be stored, the iteration cap, the turn deadline); Stop is in `test-chat-cancel.js`
- Frontend: Manual testing via development server (no client test script configured)

## Common Gotchas

1. **ROS Bridge Dependency**: Server requires ROS bridge running for ROS devices, even if not all devices use ROS
2. **Port Conflicts**: Frontend dev server (3000) and backend (4000) must not conflict. MCP server uses port 3001 for SSE debugging
3. **WebSocket Reconnection**: Clients auto-reconnect, but may miss events during disconnect
4. **State Machine Transitions**: Mission state changes require explicit state machine events
5. **Device Health Checks**: Devices marked OFFLINE after 30s without position updates
6. **Coordinate Systems**: three frames in play, don't mix them up — GeoJSON/map UI uses `[lon, lat]`; mission planning (`missionDataXYZ`, `mip_planner`) uses local ENU `[x, y, z]` meters; `missionEncodeConfig.js` then maps those XYZ values straight into fields literally named `latitude`/`longitude`/`altitude` for the ROS/PX4 bridge — the field names are misleading, they don't hold geodetic degrees
7. **Redux Migration**: Old planning format uses indexes, new format uses baseId references
8. **Git Submodules**: Remember to initialize/update submodules after cloning (`git submodule update --init --recursive`)
9. **MCP Server**: When developing MCP tools, the server auto-restarts may cause temporary disconnections (auto-reconnection handles this)
10. **Controller statics share one namespace**: controllers mix HTTP handlers (`(req, res)`) and facade methods for other models as `static` fields of the same class. A second `static` with the same name silently replaces the first — a facade `getMission(missionId)` once overrode the `GET /api/missions` handler and broke the mission list with no error. Give facades distinct names (`getMissionById`), and grep for the name before adding one.
11. **Tests and the real database**: always run tests through `pnpm test` (it sets `DB=false DB_STORAGE=:memory: LOG_FILES=false TERRAIN_PROVIDER=none`). A plain `node --test` of any file that imports `common/sequelize.js` opens — and runs startup migrations on — `data/sequelize.sqlite`, and anything that logs writes into `logs/`. Background intervals that start at import time (e.g. `DeviceHealthMonitor`, `RosConnection`) must call `.unref()` so tests exit cleanly without `--test-force-exit` (which in Node 20 can silently drop trailing subtests before stdout drains).
12. **`positionsModel.getByDeviceId` is synchronous on purpose**: it only reads the in-memory cache, and `missionSignals` / `events.js` call it without `await`. While it was `async` they read a Promise, so the mission anomalies, `wp_reached` and the event position silently never worked. Keep it synchronous (`test/mission/test-mission-signals.js`).
13. **Node 20 APIs only**: the server runs on Node 20 (`.nvmrc` v20.19, `pnpm test` uses it), so no
    `Map.groupBy` / `Object.groupBy`, `Set.prototype.union`/`intersection`, `Promise.withResolvers` or
    other Node 21+ builtins. `eslint-plugin-es-x` (`flat/restrict-to-es2023` in `eslint.config.js`) now
    catches these at lint time regardless of which code path exercises them — `engines` (`>=20`) alone
    never did, it's not enforced by anything.

## External Dependencies

- **ROS Noetic / ROS2**: For UAV communication (optional, based on protocol — see `models/ros/` for the ROS1→ROS2 split)
- **Smart-Flies-MUAVPlanner** (sibling submodule, Flask, port 8004): the external planner the GCS asks for missions (`/mission_request`, `/get_plan`); registered in `config/planning/planners.yaml` (see Mission planners). It receives each device's `vehicle` profile (see Device models)
- **MIP Planner** (`mip_planner/`, sibling FastAPI service, port 8000): python-mip/CBC solver, used by `llm_mission_evaluator` to evaluate the LLM planner; not called by the GCS server
- **PostgreSQL/SQLite**: Device and mission persistence (optional, based on DB config)
- **MediaMTX**: Video streaming server
- **OpenStreetMap**: Map tiles (can be self-hosted for offline use)
- **Glyphserver**: Font rendering for maps (optional)
- **MCP Server** (submodule, `mcp_server/`): Model Context Protocol server for LLM tool integration (optional, based on LLM config)
- **LLM providers**: OpenAI, Google Gemini, Anthropic Claude, or any OpenAI-compatible server (Ollama, llama.cpp, vLLM, LM Studio…) — selected via `LLM_PROVIDER`
