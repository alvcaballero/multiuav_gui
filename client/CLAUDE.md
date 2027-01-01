# Client CLAUDE.md

## Directory Structure

```
client/
├── index.html              # Vite entry point
├── vite.config.js          # Vite 8 (Rolldown) configuration
├── package.json            # Dependencies (React 19, MUI 9, MapLibre 6); Node >= 22 (.nvmrc)
├── eslint.config.js        # ESLint configuration
├── build/                  # Production build output
├── public/                 # Static assets
└── src/
    ├── index.jsx           # React entry point
    ├── App.jsx             # Main app component with routing
    ├── AppThemeProvider.jsx # MUI theme configuration
    ├── Navigation.jsx      # Route definitions (lazy-loaded pages)
    ├── ServerProvider.jsx  # Server initialization wrapper
    ├── SocketController.jsx # WebSocket lifecycle manager
    ├── ErrorBoundary.jsx   # Top-level error boundary
    ├── reactHelper.js      # React utility functions (useCatch, useAsyncTask, ...)
    ├── store/              # Redux state management
    ├── pages/              # One file per main route; helpers live in feature subfolders
    │   ├── MainPage / MainPage3D, MissionPage / MissionPage3D, PlanningPage,
    │   │   DevicePage / DevicePage3D, CameraPage, ChatPage, Scene3DEditorPage
    │   ├── planning/       # Hooks used only by PlanningPage (actions, redux handlers). The page NEVER talks to a
    │   │                   #   planner: `previewPlan` (POST /api/missions/preview: shows the plan in the editor, creates
    │   │                   #   nothing, sends nothing) goes through the GCS server, the bridge between planners. "Plan and
    │   │                   #   fly" (swipe confirmation) sends the whole flow instead: `POST /api/missions/requests` with
    │   │                   #   no date, which takes off when the plan arrives. The page sends
    │   │                   #   the planner chosen in the Planning tab (`GET /api/planners?missionType=` says which can
    │   │                   #   plan the objective and why not the others; '' = automatic) and the device ↔ base pairs ON
    │   │                   #   SCREEN, saved or not. Its action buttons sit in a fixed footer; only the lists scroll.
    │   │                   #   Objectives of type `path` / `area` are drawn vertex by vertex: a click (element or empty map)
    │   │                   #   adds to shape `shapeNumber`, "New line/area" starts the next, a whole group from the list is
    │   │                   #   its own shape (`planningService.js`, tested in server/test/client/test-planning-shapes-client.js)
    │   ├── device/         # DevicePage panels (header, stage, mission, telemetry, telemetry log,
    │   │                   #   manual control) and its hooks (capabilities, commands, telemetry log, keys).
    │   │                   #   The telemetry log shows the DECODED position diffs, not raw messages
    │   ├── deviceMessages/ # DeviceMessagesPage (/device/:id/messages): the raw messages of one slot of a
    │   │                   #   device as they reached the server (before decode), as a JSON tree. Asks for
    │   │                   #   them over the shared WebSocket (raw:subscribe / raw:unsubscribe, see
    │   │                   #   server/CLAUDE.md); the messages stay out of Redux (up to 10 per second).
    │   │                   #   The first one may be the server's stored copy (`cached`, `ageMs`). The
    │   │                   #   list shows each slot's rate/health from GET /api/devices/:id/telemetry.
    │   │                   #   The list is the category's `subscribers` minus the slots whose capability the
    │   │                   #   device lacks (`useSlotCapabilities`: slot → capability from GET
    │   │                   #   /api/device-models/capabilities, against `device.capabilities`): the server never
    │   │                   #   subscribes those, so offering them was a message that could not arrive. The lidar
    │   │                   #   cloud arrives as a summary without its `data` (server/CLAUDE.md › on-demand slots)
    │   ├── reports/        # What the planner warned about (`plan.warnings`) shows in the plans report and the mission's.
    │   │                   #   EventsPage, ReplayPage (/reports/replay?deviceId=1,2&from=&to=: the URL is its state),
    │   │                   #   Mission*Report*Page, missionDetailReport/ (its sections; pure rules in reportFormat.js)
    │   └── other/          # TopicsPage (+SquareMove), MissionPageTest
    ├── components/         # Feature components, grouped by domain
    │   ├── chat/           # ChatDrawer, ChatPanel, ChatThread, ApprovalCard, ToolCallRow, ChatInput, useChatLogic, chatTheme
    │   ├── devices/        # DeviceList, DeviceRow, StatusCard, AddDevice (dialog), DeviceCameraEditor, DeviceFilesEditor
    │   │                   #   (each entry a DeviceSourceCard), useFilter (status + vehicle type, `filter.vehicleTypes`
    │   │                   #   by `platform.vehicleType`; persisted, so tolerate the key missing),
    │   │                   #   DeviceRow shows the height ("H", over home when the device has one: any protocol; else the
    │   │                   #   local position's, ROS only; else "AMSL", said as such) and the distance to home ("D"), from
    │   │                   #   `common/util/homeGeometry.js`, shared with the device page's TelemetryGrid and tested from
    │   │                   #   server/test/test-home-geometry-client.js,
    │   │                   #   FlightStateMarks (DeviceRow and StatusCard, next to the name): a route icon while the GCS task
    │   │                   #   is `commanded` / `running` (never read from `flightMode`, which is written as text: a robot may
    │   │                   #   run a GCS mission in Offboard, or be in Mission mode with a route the GCS did not send) and,
    │   │                   #   for a VTOL, a multirotor / plane icon (`vtolMark`; a plain MC only when
    │   │                   #   `platform.vehicleType` is `vtol`, ArduCopter reports it too). Both views then write
    │   │                   #   `compactSummary`, the vehicle summary without the VTOL word,
    │   │                   #   DeviceRow: the task or onboard chip goes on the NAME line, without WP count while the
    │   │                   #   task has not taken off (`init`); "online" is written only when there is no summary (the avatar dot says it),
    │   │                   #   DeviceRow (an RTK mark only with the `rtk` capability: green while `positionSource` is
    │   │                   #   `position_rtk`, grey while it flies on GNSS),
    │   │                   #   DeviceIdentityEditor (shared by AddDevice and settings/SettingsDevicesPageEdit), in the
    │   │                   #   order the parts depend on each other: name → device MODEL (what it is,
    │   │                   #   GET /api/device-models) → interface/category (one the model lists,
    │   │                   #   GET /api/category?deviceModel=&details=true; a variant follows the one it `extends`)
    │   │                   #   → protocol (only those that carry the interface's `messageFormat`, from
    │   │                   #   GET /api/server/protocol, disabled ones greyed out; set by itself when only one does,
    │   │                   #   as for MAVLink) → the protocol's attributes. `withModel` / `withCategory` /
    │   │                   #   `withProtocol` (deviceIdentity.js, tested in server/test/test-device-identity-client.js)
    │   │                   #   clear what a change invalidates. See server/CLAUDE.md › Device models.
    │   │                   #   Under the model, a box per capability it declares (GET /api/device-models/capabilities
    │   │                   #   for the labels): `withCapability` stores only what differs from the model in
    │   │                   #   attributes.capabilities. A device's own `capabilities` (effective, from getAll) gate the
    │   │                   #   UI: e.g. StatusCard's threat buttons need `threat_detection`, never a category name.
    │   │                   #   The forms show the stream sources (DeviceCameraEditor) only with `camera_stream` and the
    │   │                   #   file sources (DeviceFilesEditor) only with `file_download` (`capabilityEnabled`, model
    │   │                   #   from `useDeviceModel`); switching one off hides its settings, it does not delete them.
    │   │                   #   The category editor (settings/SettingsCategoryPageEdit) loads `/raw`, the file as written.
    │   │                   #   A device is DRAWN by `device.platform` (icon, model3d, vehicleType, from its model):
    │   │                   #   `deviceIconKey(device)` / `getModelPath(platform.model3d)`, never by the category name.
    │   │                   #   The map icon: `mapIcons` (map/core/preloadImages.js) has ONE key per vehicle type (the generic model of each
    │   │                   #   type names it) plus the few models with a look of their own (`dji_*`, `catec`, `submarine`); a new vehicle
    │   │                   #   type needs its icon there (server/test/test-device-models.js checks it).
    │   │                   #   `platform.model3d` comes resolved by the server (a `/api/device-models/<model>/model` URL, the
    │   │                   #   generic's when a private model is missing): nothing to register here. `ModelLoader` keeps only the element and base models.
    │   │                   #   A device has no `ip`: a camera's address is `camera[].host`, in DeviceCameraEditor
    │   │                   #   (required unless Websocket). See "Device attributes" below
    │   ├── mission/        # MissionPanel, MissionStats, MissionElevation, Route/Waypoint lists, tracking.
    │   │                   #   WORDS ON SCREEN: what is edited, checked, saved or loaded is a "Plan" made of "Tasks";
    │   │                   #   "Mission" is only a flight (command, pause, stop, reports). The code still says
    │   │                   #   `state.mission` and `route` for the plan being edited: never show those names.
    │   │                   #   The editor asks the mission catalog FOR THE ROUTE'S DEVICE (`missionCatalogUrl`,
    │   │                   #   `?deviceId=`): it offers only what that vehicle can carry. MissionValidation is the
    │   │                   #   Validate button: POST /missions/check, the server's rules (never re-implemented here).
    │   │                   #   `MissionElevation` draws the elevation profile. The clearance over the ground (red where it is
    │   │                   #   under the minimum: the validator's rule) is derived in `common/util/elevationProfile.js` from what
    │   │                   #   the server measured once, so a waypoint height that changes needs no new terrain request.
    │   │                   #   Heights are over the takeoff the plan has for each task (its first waypoint, or where the
    │   │                   #   vehicle's task before ended), here, in the 3D view (`takeoffPlaces`, the mirror of the
    │   │                   #   server's `takeoffsInOrder`) and in the validator, never over where the vehicle is now; a
    │   │                   #   change of a route's device, dependencies, `mode_landing` or `altitude_ref` does ask again.
    │   │                   #   The rule is the same for every interface. Dragging over the
    │   │                   #   chart zooms the distance axis (`zoomRange`, `inRange`: the vertical scale fits the window);
    │   │                   #   "Reset zoom" or a new profile / another route goes back to all of it. Unknown ground is
    │   │                   #   never drawn as 0: a grey band, a "Terrain not checked" chip (its reason is kept in
    │   │                   #   `state.mission.elevation.warning`) and Retry; with no takeoff ground the routes are drawn
    │   │                   #   over their takeoff point instead of over the sea (`plotProfile`). The KML follows the same
    │   │                   #   rule (`common/util/missionKml.js`): no takeoff ground = `relativeToGround`, and it says so.
    │   │                   #   `useLoadMission` is every "Load plan" (Menu and Navbar): it asks first, with the
    │   │                   #   check's `battery` warnings of the ROOT tasks (`common/util/lowBattery.js`), whether to take
    │   │                   #   off under the battery minimum ("No" loads nothing), and then runs `loadPlanOnDevices`
    │   │                   #   (`common/util/missionApi.js`): stores the plan if it is new or edited (`POST /missions/plans`,
    │   │                   #   once: a retry reuses it) and `POST /missions/plans/:id/load` (`?allowLowBattery=true` in the
    │   │                   #   QUERY). 409 `LOADED_MISSION` asks before cancelling what those vehicles have loaded
    │   │                   #   (`replaceLoaded`); 409 `PREFLIGHT` lists its problems. After a load, the `warnings` it
    │   │                   #   answers with go in a dialog (`loadWarningsToShow`, `common/util/missionProblems.js`, tested
    │   │                   #   from server/test/test-mission-problems-client.js): all but the low battery of the roots,
    │   │                   #   which was asked before
    │   ├── camera/         # CameraDevice, CameraDevicePanel, CameraMediaMTXPlayer, SocketCameraCanvas
    │   ├── commands/       # CommandCard (send-command dialog). Labels, params, confirm and severity of
    │   │                   #   each command come from GET /api/commands/types (server command_schema.yaml)
    │   ├── layout/         # Navbar, Navbar2, MainToolbar, Menu, MenuItems, menu/ (popovers)
    │   ├── playback/       # Replay of recorded positions, shared by ReplayPage and the mission report: PlaybackView
    │   │                   #   (2D/3D), PlaybackControls, PlaybackDrones. See "Playback of recorded positions"
    │   └── planning/       # PlanningToolbar, ElementsTab, PlanningTab, SettingsTab, BaseList, ElementList
    ├── settings/           # Settings pages (devices, categories, element types, geofences). GeofencesPage is list,
    │                       #   form and map on ONE screen: a draft, nothing saved before Save. Geofences are drawn (maps;
    │                       #   walls with no ceiling in 3D, scene3d/scene/R3FGeofences) and alerted on in flight
    │                       #   (server/models/geofenceMonitor.js); no plan is checked against them (TODO.md)
    ├── map/                # Map rendering (MapLibre GL): controls, core, devices, draw, environment, mission, transform
    ├── scene3d/            # 3D visualization (React Three Fiber)
    ├── common/             # Shared by several features — same idea as traccar-web's `common/`
    │   ├── components/     # Generic UI: PageLayout, ErrorHandler, SelectField (with emptyValue={null} it
    │   │                   #   auto-selects the first item passing its KEY (like a click; `onChange(e, items)`), and keeps its old
    │   │                   #   list until a new endpoint answers: remount it with a `key` when the list changes;
    │   │                   #   `itemDisabled` greys items out), RemoveDialog, SelectList,
    │   │                   #   SaveFile, PositionValue, SwipeConfirm (see note below), form fields, and
    │   │                   #   ObstacleAvoidanceSensors (top-down view of obstacle_info; helpers
    │   │                   #   in util/obstacles.js)
    │   ├── theme/          # MUI theme (palette, dimensions, component overrides)
    │   └── util/           # formatter, converter, fetchs, missionConvert, missionGeo, preferences,
    │       │               #   commandTypes (mirror of the server CommandType; never which ones a
    │       │               #   device has — that's /api/commands/types),
    │       │               #   vehicleState (mirror of the server ARM_STATE / FLIGHT_PHASE / FLIGHT_MODE
    │       │               #   plus the text to show for each — see below),
    │       │               #   usePersistedState/useQuery/useMarkerTypes/useMissionFile, and the
    │       │               #   former services (planningService, fileService, missionPlanLoader,
    │       │               #   sendChatMessage, toolApproval)
    │       └── styles/     # Domain color maps: eventStyle, missionStatus, routeColors
    └── resources/          # Static resources image assets
        ├── images/             # Image assets
        ├── 3d/                 # 3D model assets
        └── lastimages/         # Recent images cache
```

### Where does a new file go?

- **A route** → `pages/` (root if it is a main page, `reports/` for report views, `other/` for the rest).
  A hook or subcomponent used by ONE page lives next to it (`pages/planning/`, `pages/reports/missionDetailReport/`).
- **A component for one feature** (chat, mission, planning, devices, ...) → `components/<feature>/`.
- **Something used by several features** → `common/`: UI in `components/`, pure helpers and hooks in
  `util/`, domain color maps in `util/styles/`, MUI theme config in `theme/`.
- **Map-only code** (layers, GeoJSON features, popups) → `map/`. Mission *data* conversion is not map code:
  it lives in `common/util/missionConvert.js`.
- Keep `common/` free of imports from `pages/` and `components/`. A few `util/` files already import
  `store/` (and `missionPlanLoader` imports `map/core/mapInstance`); do not add more.
- The UI has no i18n: write plain English text, never traccar-style keys (`sharedName`, `positionIgnition`, ...).

## Architecture Overview

### State Management

**Client-side State (Redux):**

- `devices`: Device list, selection, follow mode
- `session`: Positions, camera feeds, markers, planning data, 3D scene, and the server connections the
  toolbar chips show (`serverROS`; `serverMQTT` is `null` when the server does not run MQTT — no chip).
  The 3D origin (`scene3d.origin`) survives a reload: `store/scene3dOrigin.js` reads it from localStorage for the
  initial state and `store/index.js` writes it when it changes (the reducer stays pure; a corrupt or blocked storage is
  the default, Sevilla)
- `mission`: Mission editing — the plan being edited, as routes (each route = one task of the server's task graph, see below)
- `activeMissions`: Live tracking of missions and their tasks, fed by `GET /api/missions/tasks` + WS `taskUpdated`
- `chat`: LLM conversation histories
- `supervision`: failure decisions, open incidents, orders given here with each vehicle's result, coverage, and the
  supervision dialog (see "Mission supervision")
- `events`, `geofences`, `errors`: Supporting state slices

### Frontend Structure

**Key Components:**

- `client/src/map/`: Map rendering, device markers, route visualization
- `client/src/components/`: feature components (ChatDrawer, device panels); generic UI lives in `client/src/common/`
- `client/src/store/`: Redux slices and selectors
- `client/src/SocketController.jsx`: WebSocket lifecycle manager
- `client/src/ServerProvider.jsx`: Server initialization wrapper

**Map Integration:**

- Uses MapLibre GL for rendering
- OpenStreetMap tiles (configurable for offline use)
- Real-time device position markers
- Live route history tracking
- Waypoint editing with drag-and-drop

**Origin: traccar-web.** The map layer (`client/src/map/`) is based on
[traccar-web](https://github.com/traccar/traccar-web) (`src/map/main/`, `src/map/core/`). That is why
layers carry `metadata['traccar:title']` and why components follow its pattern: a component adds its
own source + layer in a `useEffect` (cleanup removes both), and a second `useEffect` pushes data with
`map.getSource(id).setData(...)`. When you need a new map layer, check whether traccar-web already has
one (e.g. `MapAccuracy`, `MapRoutes`, `MapGeofence`) and port it instead of inventing a new pattern.
Adaptations vs. upstream: `map` comes from `core/mapInstance`, no `toMapCoordinates`/`useTranslation`.

**Obstacle widgets follow the capability.** `useDeviceCapabilities().obstacle` (the "Collision" chip, the device page's
alert and sensor widget) is `obstacle_sensing` in `device.capabilities` AND the category's `obstacle_info` slot, like
`lidar`: the server only subscribes the slot for a unit that has the capability, so a category-only test showed a widget
that never got data. The x500 declares it `optional`: switch it on per device.

**Collision sensor arcs (`map/devices/MapCollisionSensor.js`):** draws one arc per side
(front/right/back/left) around the UAV from `position.attributes.obstacle_info`
(`[down, front, right, back, left, up]`, meters, 100 = no reading) rotated by `position.course`.
Closer obstacle → arc closer to the icon, more opaque, green→yellow→red; beyond `MAX_RANGE` nothing
is drawn. Radius is in screen pixels (recomputed on `zoom`), not real meters. `mode="selected"`
(default) draws only the selected device, `mode="all"` draws every UAV with a position.
Its colours are `HAZARD` (`common/theme/palette.js`), the same scale as the sensor widget, the device page alert
and the exclusion zones (`MapObstacles`): `obstacleColor(d)` for a fill, `obstacleTextColor(d)` (`HAZARD_TEXT`) for
a distance written on a light background — amber text on white is unreadable. It is a scale of its own, not
`STATUS`: "clear" is not "finished well".

**Layer visibility toggling (`traccar:title` metadata):**

`client/src/map/controls/MapSwitcher.jsx` builds its layer-visibility menu by scanning
`map.getStyle().layers` for a `metadata['traccar:title']` string on each MapLibre layer, grouping
layers that share the same title, and toggling their `visibility` layout property together. It
re-scans on every `styledata` event, so newly added layers are picked up automatically.

To make a layer group togglable from MapSwitcher, add matching metadata to every `map.addLayer()`
call that belongs to that group:

```javascript
map.addLayer({
  id: 'geofences-fill',
  type: 'fill',
  metadata: { 'traccar:title': 'Geofences' },
  // ...
});
```

All layers sharing the same title are shown/hidden as one unit — tag every layer in the group, not
just one, or part of it will stay stuck visible. Existing examples: `map/environment/MapGeofence.js`
(`'Geofences'`) and `map/environment/MapObstacles.js` (`'ObstaclesRegions'`).

The hidden list (`hiddenMapLayers`) is persisted once for every page, so a title hides its layers wherever they
carry it. That is why `map/devices/MapPositions.js` only tags its layers when the page passes `layerTitle`: the
mission editor (`MissionPage`, `'Devices'`) lets the robots be hidden to see the waypoints under them, while the
live map (MainPage) passes none and its aircraft can never be switched off from there.

**3D view controls & layers (`client/src/scene3d/`):**

The 3D view (React Three Fiber) has no MapLibre `map` object to call `addControl` on, so
`client/src/scene3d/controls/registry/` implements the same *convention* in plain React:

- `Scene3DControlProvider` renders one absolutely-positioned `<div>` per corner
  (`top-left`/`top-right`/`bottom-left`/`bottom-right`) that stacks its children via flexbox —
  the 3D equivalent of MapLibre's per-corner control containers.
- `<Scene3DControl corner="top-right">...</Scene3DControl>` portals its children into that
  corner's container. Wrap any new control's JSX in it instead of hand-picking a
  `position: absolute; top: <px>` offset — it stacks automatically below the existing controls
  in that corner. See `Scene3DNavigationControl.jsx`, `DownloadYamlButton.jsx`,
  `ScreenshotButton.jsx` for examples.
- They LOOK like the 2D map's MapLibre controls: a single button is `ControlButton` (29 px white box, a
  `fontSize="small"` icon in `#333`, `title` as its tooltip), a group of buttons uses `controlStyles.js`
  (`controlSurfaceStyle`, `controlButtonStyle`, `controlDividerStyle`), and the corners keep MapLibre's 10 px
  margin and gap. Never an MUI `IconButton` with a `primary` icon: it was 40 px and blue next to a 2D map of 29 px
  dark ones.
- `Scene3DControlProvider` must wrap the `<R3FCanvas>` (and its sibling control components) in
  `Scene3DCanvas.jsx`; controls themselves render as normal React siblings, not inside the canvas.

Layer visibility toggling is the `scene3d` equivalent of `traccar:title`, implemented in
`client/src/scene3d/layers/`:

- `Scene3DLayerProvider` holds the set of currently mounted layer titles and which are hidden
  (persisted via `usePersistedState('hiddenScene3DLayers', [])`).
- `useSceneLayer('My Title')` self-registers a scene component under that title and returns
  whether it should currently render. Multiple components can share a title to toggle together.
- `Scene3DLayerSwitcher.jsx` (a `Scene3DControl`) lists every registered title in a menu with a
  `Switch`, mirroring `MapSwitcher.jsx`.

To add a new toggle: call `useSceneLayer('Title')` in the component and use its return value to
mount conditionally — no changes needed in `Scene3DLayerSwitcher.jsx`, it picks up new titles
automatically. `client/src/scene3d/controls/OrientationGizmo.jsx` is intentionally NOT part of
this system — it renders directly into the WebGL canvas via `gl.setScissor`/`setViewport` inside
`useFrame`, not as an HTML overlay, so it can't be portaled like the other controls.

**Device motion in 3D (`scene3d/scene/R3FDevices.jsx`).** Positions arrive at 2 Hz (server
`WS_POSITIONS_INTERVAL_MS`). Each sample is reached at CONSTANT speed, starting from where the drone is drawn
(snapshot interpolation; yaw along the shortest arc), over the AVERAGE gap × `PLAYOUT_MARGIN` (1.2), so the 3D view
shows the drone about 1.2 intervals behind the telemetry — on purpose. A per-frame `lerp(target, k)` eases toward
every sample: fast after it arrives, slow before the next, a speed sawtooth seen as jumps when flying fast. Without
the margin a sample arriving a few ms late stops the drone for a frame twice per second: invisible with a still
camera, the whole world freezing with follow on. The gimbal (the camera's frustum, a `CameraHelper`) is eased the
same way, as its own stream (`retime`). The motion effect is keyed on the position VALUES, not on the sample
object (rebuilt for every device on each tick). The camera's follow (`CameraControls`) follows the device's group
(`deviceObjectName(id)`), what is drawn: it eases in, then stays LOCKED on it (easing after a moving target leaves
it off-centre and wobbling); raw telemetry, always eased, only when the device is not in the scene. The devices move
in `useFrame` priority `-0.5`, after OrbitControls (`-1`) and before the follow (`0`), so the camera never chases
the previous frame's drone.

**Lidar point cloud (`scene3d/lidar/`, `pages/device/DeviceStage.jsx`).** The `Lidar` button of the device page (3D view
only, and only with the device's `lidar_3d` capability and an interface that has the `lidar_3d_points` slot) turns the viewer on; Low / Medium / High pick how many points
and how often (`LIDAR_LEVELS`, mirrored from the server in `common/util/lidarFrame.js`, which also decodes the binary
frame; `server/test/test-lidar-frame-client.js` guards the mirror). `DeviceScene3D` gives `{ deviceId, level, onStatus }`
through `LidarCloudContext`, and `R3FDevices` draws `R3FLidarCloud` INSIDE the group of that device (it moves and turns
with it). The component owns the WS side (`lidar:subscribe` while mounted, `lidar:unsubscribe` on cleanup, a new subscribe
on a level change) and copies each frame into a fixed `BufferGeometry` from `useFrame`: points never touch Redux or React
state. Sensor frame (x forward, y left, z up) → the device group's (-y, z, -x); the sensor's mount offset is not applied.
Points are a fixed 4 px (`sizeAttenuation` off) and skip the depth test: the scene's camera sits 100+ m away, where a
30 cm point is one pixel, and what the lidar sees of the ground lies ON the scene's ground plane, which would hide it.
The 3D view is a picture-in-picture while the device page is on `Camera`: switch to `Map` to see the cloud large.
Never on by itself: it costs the fleet bandwidth, so it dies with the 3D view.

### Missions as task graphs

The server runs a mission as a graph of tasks (one device per task, `depends_on` between
them — see `server/CLAUDE.md` › Mission Planning System). The client side:

- **Editor (`/mission`, `store/mission.js`, `components/mission/RouteRouteList.jsx`)** still
  edits `route[]`, but every route carries its task fields: `task_id`, `depends_on`, `action`
  (`params` are the existing "Route Attributes"). Rules that keep it consistent:
  - `task_id` is assigned **once** and never derived from the list position (`nextTaskId`:
    first free `T<n>`), both in `addRoute` and when a plan is loaded (`RuteConvert`). A
    position-derived id would rename a task — and break every `depends_on` pointing at
    it — whenever an earlier route is deleted.
  - `deleteRoute` removes the deleted `task_id` from every other route's `depends_on`.
    A dangling dependency makes the server reject the whole plan.
  - The "Depends on" field only offers the OTHER routes. Everything else about the graph
    (cycles, two unordered tasks on one UAV) is validated by the server on load; its `400`
    message is shown to the user — don't duplicate those rules here.
- **A stored plan nobody edited is flown by its id** (`{ planId }`), so flying it again does not store a copy.
  `state.mission.savedPlan` = `{ id, route }`, set by `planSaved` when a stored plan enters the editor
  (`missionPlanLoader`, the server's `missionPlan` push) and after a load; `savedPlanIdOf` compares its `route` with
  the current one BY REFERENCE: any reducer that changes a route makes it an edit, with nothing to remember. So a
  reducer must not write a route when nothing changes (a `delete` of an absent value counts). `updateMission` clears
  it, and the id is never read from the data of a plan (a file or an LLM could carry another one).
- **The plan on screen rule** (`common/util/commandRule.js`, pure, `server/test/client/test-command-rule-client.js`):
  nothing that sends a vehicle acts on a plan the operator is not looking at. `planBlock(planId, state.mission)` is the
  check for any stored plan (schedules use it too); `commandBlock` adds what a mission needs (`init`, a loaded
  task, not expired) and `getCommandBlock` (store) is the ONE selector. Menu's Fly! and `CommandConfirm` (the only
  confirmation that commands: Menu, MainPage, MainPage3D) show the reason and offer the mission's plan; it is asked
  again when the swipe ends, for the mission selected when the card opened. Never compare missions or plans by name.
- **What may replace the editor** (`canReplaceEditor`, `hasUnsavedWork`, same file): a plan the server pushes
  (`missionPlan`) does not replace unsaved work nor the plan of a selected mission waiting for its command: it waits in
  `state.mission.incomingPlan` (`IncomingPlanNotice`, "View plan"). The operator picking a mission or viewing that
  plan over unsaved work is asked first (`useDiscardConfirm`, `useShowMissionPlan`). The auto-select of
  `SocketController` on mount follows the same rule.
- **A takeoff held after a battery wait** (server/CLAUDE.md › Dispatcher): tasks carry `waitState`, `takeoffAt`,
  `autoTakeoff`, `minBattery` and `errorMessage` in `store/activeMissions.js`. `components/mission/TakeoffControls`
  is the ONE block (reason or countdown, battery now / needed, Continue · Pause countdown · Cancel task with a
  confirmation): it is used by `TakeoffPanel` (floating, rendered once in `App.jsx`, only `ready` and `countdown`
  tasks), `TaskTrackingRow` and the device page's `MissionControlCard`. The countdown is the server's; the client only
  draws it (`useSecondsLeft`), from `takeoffInMs` when the event brings it so a skewed clock does not matter. The
  editor's "Auto takeoff" box is `wait_for.auto_takeoff`, shown only with a battery wait.
- **Mission supervision** (server/CLAUDE.md › Pause/resume/abort, Relief, Obstacle assistance). Rules (which buttons,
  what asks first, incidents, decisions, texts) are pure in `common/util/supervisionRules.js`, tested from
  `server/test/client/test-supervision-rules-client.js`; calls in `components/mission/supervisionRequests.js`, state in
  `store/supervision.js`. `TaskSupervision` (task row and the device page's card): `controlState`, `OrderControls`,
  open incidents, "Obstacle options" (`OBSTACLE_BLOCKED`), "Relieve" (task `error`/`cancelled`). The tracking panel
  adds "Pause/Resume/Abort all", incidents and coverage (from `GET /missions/:id/status`). Pause is one click; abort
  and a resume of several ask first; a result that is not `confirmed` is never shown as success. Abort stays on a closed
  task or mission while its vehicle reports armed or airborne (the server may still refuse). `SupervisionHost`, once in
  `App.jsx`: `DecisionPanel` (pending `missionDecision`, floating, not modal, under popovers) and the confirm, relief
  (launch behind its own confirmation) and obstacle dialogs. Incidents come from `mission_incident` Events, seeded from
  `/status` on every socket connection. No request here has a client timeout. The toolbar's pause / resume / abort are
  the same mission orders on the SELECTED mission: never send raw Pause/Resume/StopMission commands to the fleet.
- **A mission waiting for its command** (`WaitingMission`, in the tracking panel): its expiry (`expiresAt`), Cancel, and
  Extend in the last 5 minutes. The store keeps `planId`, `expiresAt` and `errorMessage` of each mission.
- **Launch and Schedules** (`components/schedule/`, `pages/SchedulesPage.jsx` at `/schedules`, pure rules in
  `common/util/scheduleRules.js`, tested from `server/test/client/test-schedule-rules-client.js`). "Launch" (toolbar,
  apart from Load and Fly!) loads AND takes off the plan on screen (`LaunchConfirm`). "Schedule" (toolbar, stored plans
  report, planning page) opens `ScheduleDialog`: local date and time, sent as ISO with that day's offset; a past date
  or an hour DST skips never leaves (`scheduleBody`), and the API functions refuse a body without `scheduledAt`, which
  the server would take as "now". The report puts the plan on screen first (`useShowSchedulePlan`); the planning page
  schedules a REQUEST (no plan yet, `requestedBy: 'operator'`), the only place that offers "plan again" besides editing
  a row that has a request. `store/schedules.js` is read on every socket connection and updated by `scheduleUpdated`
  (a reconnection also refetches missions and tasks, never the editor nor the selection). A schedule is confirmed only
  through `ScheduleConfirm`, which shows its plan first, applies `confirmBlock` (plan on screen, row unchanged since
  the card opened) when it opens and when the swipe ends. It and the "Schedule" dialog of the plan on screen are
  rendered once, in `App.jsx` (`ScheduleHost`), and asked for through the store (`useReviewSchedule`,
  `openPlanDialog`). What waits for a person also shows on the active missions icon (badge) and popover.
- **Wire format:** a plan is stored as `{ tasks }` built by `routesToTasks`
  (`common/util/missionConvert.js`); `RuteConvert` reads `tasks[]` (v4), `route[]` (v3) and legacy.
  A route keeps its task's `altitude_ref` (`TASK_META`): absent = heights over the takeoff point, which is what
  the editor writes; dropping an `amsl` would fly that plan its home altitude too high
  (`server/test/test-mission-convert-client.js`).
- **Waypoint actions** come from the catalog of the route's device; an action whose `payload` is a `select`
  (`vtol_transition`: to fixed wing / to multicopter) is a dropdown committing the option's number.
- **Tracking (`store/activeMissions.js`)**: tasks are keyed by **task id**, never by
  `deviceId` — a device can run several tasks of one mission. `upsertTask` merges: the
  diagnostics-only updates from the server's waypoint tracking carry no
  `taskKey`/`action`/`dependsOn`, and replacing the task would erase them.
- Task status styles live in `common/util/styles/missionStatus.js` (`taskStyle`); `init` is shown as
  "Waiting" (for its dependencies), `skipped` means it never ran because a dependency failed.
- Their colours, and the events', come from `STATUS` in `common/theme/palette.js` (also `palette.status` in `sx`),
  which fixes what a colour MEANS across the app: blue in progress, green finished well, amber needs the operator
  or went partly wrong, red failed, grey not started, blue-grey stopped. The assistant panel follows the same rule
  with its own shades (`StatusTag` tones are named like `STATUS`). Never pick a status colour in a component,
  nor the text on it: `missionStyle`/`taskStyle` return the chip's `sx` (spread it, don't rebuild it from `color`)
  and `textColor`, and events have `eventTextColor`, all from `contrastText()` (white on the solid shades, dark text
  on the light ones — all at WCAG AA). "Downloaded" is `outlined` (no fill, inset outline) so it does not read as a
  second "Done"; a status built outside the maps (the anomaly chip) goes through `statusStyle()` too.

### Vehicle state (`position.attributes`)

The server sends the vehicle state already canonical, as three independent axes — never a firmware
label (see `server/CLAUDE.md` › Message Decoding):

- `armState`: `ARMED | DISARMED | UNKNOWN`
- `flightPhase`: where it is — `ON_GROUND | TAKEOFF | IN_AIR | LANDING | UNKNOWN`
- `flightMode`: how it is flown — `MANUAL | ASSISTED | HOLD | MISSION | RTL | OFFBOARD | …`
- `vtolState`, only a VTOL has it (absent on anything else): `MC | FW | TRANSITION_TO_FW | TRANSITION_TO_MC | UNKNOWN`

A vehicle that reports them (DJI PSDK) also has `controlSource` + `controlAuthority` (who holds the control
authority: the device header's "Control" stat, green only when the onboard computer holds it), `missionExecState`
(its own mission: the "Mission" cell of `TelemetryGrid`, and `paused` in `useMissionActions`, so a pause from the RC
shows) and `missionEvents` (newest first, the last few under `TelemetryGrid`; a stop before the end in red). They
live there and not in `MissionControlCard` because that card leaves when the stop closes the task.

`common/util/vehicleState.js` mirrors those constants (`server/test/test-vehicle-state-mirror.js` fails
if they drift) and owns the text to show: `armLabel` / `phaseLabel` / `modeLabel` / `vtolLabel`, which return `null`
for `UNKNOWN` or an absent attribute — the caller picks a dash (stats) or nothing (captions). Compare
against the constants (`flightMode === FLIGHT_MODE.RTL`), never against a string or the label. The
old `navState` and `landed_state` no longer exist.

`attributes.gps`, `.attitude` and `.radio` are read through `freshReading(position, key)` (`deviceState.js`): null when that
reading stopped while the device kept talking. `altitudeAlert(position)` (`deviceHealth.js`) is the height warning (120 m over
home or takeoff, nothing with only AMSL): it feeds the semaphore and the altitude cell, and commands nothing. The SiK radio gets
no level or colour (`LinkChip`, `TelemetryGrid`): its units depend on the radio.

### Playback of recorded positions

`common/util/playback.js` (pure: samples, `positionAt`, gaps, replay URL, `fetchRecordings`) and `playbackClock.js` (ONE clock
for all the drones), tested from `server/test/client/test-playback-client.js`. The map and the 3D scene read the clock every
frame (`onFrame`), outside React; the interface uses `subscribe`. A silence over `MAX_SILENCE_MS` (35 s; the sampler's heartbeat
is 30 s) is a gap: never interpolate across it. Recorded and live positions are never mixed: `MapMissions` and `R3FMission`
take a `positions` prop, and `Scene3DCanvas` takes `recorded`, which removes the live devices. `scene3d.origin` is only
borrowed: `R3FReplay` restores it on unmount and on `pagehide`.

### Device attributes (`device.attributes`)

A device's own settings that depend on something else about it — its protocol, its category, or another
attribute — live in `device.attributes` (JSON), not in columns. Today the only one is mavlink's `{ systemId }`
(1..254). The server declares them as groups in `ATTRIBUTE_GROUPS` (`server/schemas/zod/devices.js`; full rules in
server/CLAUDE.md › Per-device attributes): strict, so an unknown key is a 400, and on `PUT` it drops the stored keys
no group applies to any more.

The client does NOT read those groups: it mirrors them by hand in `components/devices/` —
`DeviceIdentityEditor` shows the field (`isMavlink(protocol)` → system id), `deviceIdentity.js` validates it
(`systemIdError`, `isDeviceIdentityValid`) and `withProtocol()` resets `attributes` to `{}` when the protocol
changes (`{}`, not `undefined`, so an edit clears them in the database too) — except the unit's own keys, which
survive a protocol or model change (`unitAttributes`: `capabilities`, and the on-board radio `radioIp` / `radioMac`,
whose fields `DeviceIdentityEditor` shows for any protocol, and the onboard computer's `companionIp`; `StatusCard`'s
`LinkChip` draws `device.link`, the server's radio link quality, and `LatencyChip` draws `device.latency`, the ping to
that computer, each only when the device has the address set). **A new group on the server needs
its field and rule added here**, or the form never sends it (or sends a key the server rejects). The server stays
the authority; the client only avoids sending what it would refuse.

### Colours (`common/theme/palette.js`)

A component never writes a hex, an `rgba()` or a `@mui/material/colors` shade: it asks the theme. In `sx` by
path (`'grey.300'`, `'toolbar.badge'`; a border is `border: 1, borderColor: '<path>'`, a path inside a template
string is not resolved), in `makeStyles` via `theme.palette.…`. Tokens are named by what they are for:

- **Meaning** — `STATUS` (state of a mission/task/event/connection), `HAZARD` / `HAZARD_TEXT` (how close a danger
  is), `GEOMETRY` (drawn shapes). Exported as constants too, for MapLibre / Three.js, which do not read the theme.
- **Chrome** — `navbar`, `toolbar`, `missionControl`, `panel`, `assignedDevice`; MUI's own `grey`, `text`,
  `divider`, `background` for the rest. `LOADER` is a constant because the page loader is inline CSS.
- **Text on a colour** goes through `contrastText()`; never fix it to white.
- **Data colours** are not theme: route colours live in `common/util/styles/routeColors.js`, and the same entity is
  drawn with the same colour in 2D and 3D (a 3D waypoint falls back to `NO_ROUTE_COLOR`, like the map).

Left as literals on purpose: the base map style (`map/core/martinStyle.js`), the 3D world (`R3FCanvas`,
`textures.js`, the gizmo axes), mapbox-gl-draw's own theme, the map and 3D controls (they copy MapLibre's native
look), video backgrounds and the HUD over video, and colours stored as data (an element type's default colour).

### Redux State Updates

- Use immer-style mutations in Redux Toolkit reducers
- Normalize data: Use maps `{ [id]: object }` for fast lookups
- Use selectors for complex queries (`store/sessionSelectors.js`)

### Migration Helpers

When changing session state structure, add migration in `store/sessionMigration.js`:

```javascript
export const migrateNewFeature = (oldState) => {
  // Transform old format to new format
  return newState;
};
```

## Notes

### Dependencies follow traccar-web

`package.json`, `vite.config.js` and `eslint.config.js` track [traccar-web](https://github.com/traccar/traccar-web):
bump to its versions and fix conflicts the way it does. We stay ahead on `maplibre-gl` (6.x), `react-router-dom`
and `@eslint-react`, and use `@vitejs/plugin-react` where traccar still has `plugin-react-swc` (Vite 8 warns SWC is no longer needed).
Node >= 22 (`.nvmrc`): `vite-plugin-static-copy` 4 requires it. React 19's automatic runtime means no `import React`.
To sync, use the `sync-traccar` skill (`client/.claude/skills/sync-traccar/`): the steps, what to keep, and the traps
already hit. Where traccar-web is on this machine: `TRACCAR_WEB_DIR` in `infra/local.env`; what it is: `infra/external.md`.

### The map's worker in the production build

maplibre-gl v6 starts its worker from `new URL('./maplibre-gl-worker.mjs', import.meta.url)`, a file next to the chunk
that holds maplibre. Nothing imports it, so the bundler never emits it; without it the map loads but never draws a
GeoJSON source, and nothing reports an error. Two separate fixes, one per mode (check both: `pnpm start` and
`pnpm build && pnpm preview`):

- **dev**: `optimizeDeps.exclude: ['maplibre-gl']`, or the pre-bundle moves the module away from its worker.
- **build**: `viteStaticCopy` copies `maplibre-gl-worker.mjs` and `maplibre-gl-shared.mjs` into `assets/` with
  `rename: { stripBase: true }` (without it the plugin keeps `node_modules/…` in the path), and `mjs` is in the PWA
  precache so the map also starts offline. After a build, an old service worker can serve the previous one: hard reload.

`build/` is in `.gitignore`: `fd`/`eza` need `-I` to list it.

### `SwipeConfirm` scope — not a chat/agent confirmation gate

`common/components/SwipeConfirm.jsx` is used ONLY for manual, human-initiated actions
from the UI (commanding a mission, through `components/mission/CommandConfirm.jsx`; launching and confirming a
schedule, through `components/schedule/LaunchConfirm.jsx` and `ScheduleConfirm.jsx`; and clearing the plan in
`Menu.jsx`). It has no relation to the LLM chat.

The chat agents have their own, separate gate: `components/chat/ApprovalCard.jsx`.
Tools listed in `TOOL_APPROVAL_REQUIRED` (default `load_mission_to_uav`, `start_mission`, `request_mission`)
park the server-side tool loop until an operator answers. Two rules that are load-bearing
rather than cosmetic:

- **A chat message never approves anything.** Only the structured response keyed by
  `requestId` (`common/util/toolApproval.js`) decides. With several requests open there is
  no way to tell which one free text meant, and guessing wrong arms an aircraft.
- **What is shown is what executes.** The gate renders the frozen input verbatim; the
  server re-checks its `sha256` before running it and refuses on any mismatch. The turn
  is never resumed by re-asking the model what it wanted.

Pending approvals live in the server DB (`ChatToolApproval`), so they survive a reload —
`pendingApprovals` in the Redux chat slice is a projection of that, never the source of
truth. Enforcement is behind `TOOL_APPROVAL_ENFORCE`.

The same card serves the eve engine (`request.source === 'eve'`), so it renders a request without knowing
which engine sent it: the answers come from `request.options` (legacy `approve`/`deny`, eve `approve`/`cancel`
or `continue`/`stop` for a session limit), `allowFreeform` / `kind: 'question'` adds an inline reply box that
sends `{ requestId, text }` without `optionId` (never on flight `tool-approval` requests), and `expiresAt` /
`inputHash` are optional (eve has neither). What
decides how a request looks lives in `common/util/inputRequest.js`, tested from `server/test/client/test-input-request-client.js`
because the client has no runner. Two differences that are on purpose: a legacy card leaves when the operator
clicks, an **eve card leaves when eve confirms** (`resolved`), because if the server cannot record or deliver the
answer it says so (`approvalFailures`, `CHAT_TOOL_APPROVAL_FAILED`) and the card must still be there; and the
turn's activity (`Thinking…` / `Working on <task>…`, `state.chat.activity`) is only reported by eve. Typing in the
chat while an eve approval is open CANCELS it (eve outcome `ignored`); it never approves.

The composer shows **Stop generating** while either engine processes a message, including the
first response: both engines create their chat row just before sending, so cancellation has a chat ID.
`chatBusy` WebSocket messages populate `state.chat.busy` per conversation; Eve also reports activity.
Stop calls `POST /api/chat/chats/:chatId/cancel`; the button is disabled while that request is pending,
and a failed request shows an error in that conversation and can be retried. A parked approval also
offers Stop, alongside Send so free-text replies remain available. Interrupted tool rows show a
Stopped icon. For eve chats, `busy` and `activity` are rehydrated on load/reopen from
`GET /api/chat/chats/:chatId/status`, alongside pending approval cards from `/api/chat/approvals/:chatId`.
Stop cancels chat processing, not already dispatched vehicle commands.

What answers the open chat is shown in the composer and in the assistant label of the thread (`agentInfo` in
`useChatLogic`): `<agent> · eve · <provider> · <model>`, or `<agent profile> · <provider> · <model>` for the legacy
engine. eve names its model only when it runs (`model.started`, stored with the usage of the request), so an eve chat
says just `eve` until its first answer (`eveModelLabel`, from the last request in `/usage`). `chat.agent`
is the eve agent or the legacy profile (`agents/*.md`, `default` when none was chosen); the server state's
`llmModel` is the default profile's model. Each legacy profile runs on the model of its `capability`, so the label uses
the `model` of the chat (or of the picked agent, before there is a chat) and `llmModel` only when that is missing.
It is a label, not a status: nothing is probed (the list of eve agents is what `EVE_AGENTS` says, not what is alive).
It is a selector only while the chat has not been created (see "One way to start a chat" below): a chat's agent is
fixed when it is created. A connection problem shows up when a message is sent, as an error in the chat
(`explainEveError` for eve: "The eve agent … is not reachable. Is it running?").

**Tokens used** (`ChatUsageMenu`, in the title bar): the chip is the total of the open chat plus its subagents; the
popover splits it into input (with its cached share), output, subagents and turns. `useChatUsage` reads
`GET /chats/:chatId/usage?detail=turns` when a message arrives, the turn ends or a subagent changes state — no
polling, because the server stores the usage of a request before it sends its messages. No chip when nothing was
recorded. No cost in money: there is no price table. **Context** is another number: what the last request sent
against the model's input limit (the server's `contextWindow.js`). From 80% it turns amber and the chip gets a dot;
with a model whose limit is not known, only the tokens.

### The assistant panel (design handoff "AI Assistant Panel")

The panel keeps the handoff's layout and density, but **looks like the app**: it has no colour and no font of its
own. `chatTheme.js` is given to the panel through a nested `ThemeProvider` (in `ChatPanel`, so the docked drawer and
`/chat` both get it). It is built from the app theme's options (`themeOptions` in `common/theme`) — a nested
provider given an object REPLACES the outer theme, so `dimensions` and the app palette exist inside the panel only
because of that. The font is the app's system stack (`FONT_FAMILY`); no web font is loaded.

What it adds is vocabulary, every value **derived** from the app with `lighten`/`darken` (`scale()`, `tones()`):
a scale for `primary` (`primary.100`…`800`), and for each state a `tint`, `tag`, `border`, `rowBorder` and `text`.
The meaning is the app's: `primary` (the app's primary) is the operator — their messages, the main actions;
`running` (`STATUS.running`) is a tool call or subagent in progress, the same blue as a running task; `success`
(`STATUS.done`) approved / done; `warning` (`STATUS.attention`) waiting on the operator; `error` (`STATUS.failed`)
rejected or failed. Only `subagent` (MUI's teal, a finished subagent) has no app counterpart. `titleBar` is the
app's toolbar colours. Red or amber written on a tint uses `error.text` / `warning.text` (darkened): the plain
colour does not reach AA there. What the panel keeps of its own is density: 34px buttons without capitals, 22px
chips, smaller body text.

**Two looks** (`chatThemes` in `chatTheme.js`, picked from the palette icon of the title bar, kept in
`localStorage` as `chatTheme`; `DEFAULT_CHAT_THEME` is `classic`): `modern` (the above) and `classic`, the panel as it
was before the redesign of 2026-10-22 — a violet title bar, a `#fafafa` ground, blue `Run: <tool>` and green/red
`Result` blocks with a 4px coloured edge, a grey `THINKING PROCESS`, rounded bubbles with the time inside (the
operator's in `userBubble`, blue), pill-shaped suggestions, no assistant label. Classic has colours of its own (it
does not follow the app); both are built by `buildChatTheme(variant)` from the same
density/components options, and each theme carries `chatVariant`. The layout of the title bar and the composer is the
same in both: only palette tokens differ (`titleBar.text`/`titleBar.subtitle` are the bar's text colours). The
transcript reads `useTheme().chatVariant` in a few places — `ChatThread` (label, `ClassicToolCall` instead of
`ToolCallRow`, the suggestions' corners), `ChatMessages` (`ClassicBubble`, `ClassicReasoning`) — and nothing else
branches on it. A new colour
token must be given in BOTH palettes of `PALETTES`.

Components ask for colours by path in `sx` (`'warning.tint'`, `'primary.700'`, `'running.main'`) — no hex. A
border is `border: 1, borderColor: '<path>'`: a path inside a template string is not resolved. In `sx`, `width: 1`
is 100%, not 1px — write `'1px'`.

- **Docked, as tall as the map**: `ChatDrawer` starts under the navbar (`theme.dimensions.navbarHeight`); only its
  width is resizable.
- **One way to start a chat, and the agent picks the engine**: a single `+`. The chat that has not been created yet
  (`draftAgent` in `useChatLogic`, the agent the server preselects unless the person picked another) shows its agent in the
  composer's chip, which opens a menu with ONE list (legacy profiles and eve agents, each tagged with its engine, from
  `GET /api/chat/agents`) until the first message is sent; from then on the chip is a label, because the agent (and so the
  engine) is fixed when the chat is created. An agent is told apart by engine + name (`common/util/chatAgents.js`, tested
  from `server/test/test-chat-agents-client.js`); the chat is created on the first message with `createChatBody(agent)`, and
  if that fails the server's reason is what the thread shows (an agent that is gone, eve off).
- **History** replaces the thread (`view` in `useChatLogic`): top-level chats only, grouped by day
  (`common/util/chatHistory.js`). `listChats` gives it `preview`, `subagentCount` and `parentChatId`.
- **Subagents** are chats with `metadata.parentChatId`. The title-bar switcher lists them (the DB list plus the
  server's in-memory registry, which knows which are running); opening one is just `handleSelectChat`. Rows reach
  that action through `ChatNavigationContext`, not props, so the `memo` of the transcript rows survives.
  Eve children are discovered by polling the subagent endpoint every four seconds while an Eve chat is
  open, including before the first child appears. Discovery refreshes the persisted chat list without
  changing the selected conversation. The switcher shows running, waiting, failed and completed states;
  selecting a child uses the same transcript and history loader as its parent.
- **A tool call and its result are one row** (`groupTranscript` in `common/util/chatMessage.js`, paired by
  `call_id`). Collapsed rows keep `content-visibility: auto`.
- **Approval card**: Approve / Reject / "Do this instead…". The last is a rejection that carries the operator's text
  (`denyReason` for legacy, the option's `text` for eve): the command is never sent. Decided requests stay in the
  thread as a line (`resolvedApprovals`, session-only; `resolvedOutcome` decides what it says).

Pure logic (`chatMessage.js`, `chatHistory.js`, `inputRequest.js`) is tested from `server/test`
(`test-chat-transcript.js`, `test-input-request-client.js`).

Design rationale and the rest of the protocol work this belongs to: `docs/plans/chat-protocol.md`.

## Known Issues Needing Architectural Decisions

### Chat message contract (no stable id, three clocks, raw-JSON fallback)

The chat wire format has no stable message id (the DB PK never leaves the backend), three
different clocks stamp the same message's timestamp, images travel and are stored as inline
base64, and an unrecognised message `type` falls through `convertMsg`
(`convertMsg` in `common/util/chatMessage.js`) into a plain text bubble via `ReactMarkdown` —
so a client-side artifact is visually indistinguishable from a real assistant message, and
markdown-significant characters in the payload corrupt what is shown.

These are symptoms of one root cause: `loadHistory` (REST) and the WebSocket emit are two
separate pipelines producing different shapes.

Full diagnosis, the proposed event-based contract, and the flight-safety requirements for
human-in-the-loop tool approval are in `docs/plans/chat-protocol.md`. That document is **proposed,
not accepted** — it needs a decision before implementation, since it changes the chat
persistence schema.

### Missing stable IDs on mission data (waypoints, bases, elements)

`react-doctor`'s `no-array-index-as-key` flags array index as `key` in three editable list components:

- `src/components/mission/RouteRouteList.jsx:266` — waypoints (`route.wp`)
- `src/components/planning/BaseList.jsx:135` — bases (`markers`)
- `src/components/planning/ElementList.jsx:115` — elements (`markers`)

All three share the same root cause: the underlying data shape (`{ pos: [...] }` for waypoints,
`{ latitude, longitude, name, ... }` for bases/elements) has no `id` field, yet the reducers
genuinely `splice()` these arrays at runtime (`missionActions.addWaypoint` with `insertAt`,
`deleteWaypoint`, `DeleteElement`, etc.) — not just append/clear. Using the array index as `key`
means inserting or deleting a mid-list item can reassign React's DOM/state to the wrong row
(an open accordion or in-progress edit jumping to a different waypoint/base).

The correct fix is adding a stable id (e.g. `crypto.randomUUID()`) at creation time in the
relevant Redux reducers (`store/mission.js` — `addWaypoint`, and the equivalent base/element
creation actions), then keying off `waypoint.id` / `base.id` instead of the array index. This was
deferred because it changes the mission data schema — it likely touches mission save/load format
(`common/util/missionConvert.js`) and possibly server-side mission parsing, so it needs a decision on
migration strategy for existing saved missions before implementing.
