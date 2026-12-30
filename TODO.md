# TODO

El ÚNICO backlog de `multiuav_gcs/`. Reglas en `CLAUDE.md` › Docs y backlog. Decisiones: `docs/decisions/`; planes
activos: `docs/plans/`.

**Cada ítem: una o dos líneas.** El porqué y el cómo van en `docs/`, el código o el commit. El detalle que tenían los
ítems de antes está en `git log -p TODO.md`. Rutas relativas a `multiuav_gcs/`.

## ALTO

- [ ] **Batería real**: Smart-Flies no lee `vehicle.battery.flight_time_min` (el x500 se planifica con 2×80 000 mAh); falta además medirlo en vuelo
- [ ] **Smart-Flies sin `ardupilot_mavlink` ni `px4_mavros`**: los planifica como `dji_M300`
- [ ] **LiDAR en x500**: el GCS lo ofrece y `px4_ros2` tiene `compatible_cases: [0, 1]`; habilitarlo o excluirlo
- [ ] **Pushear `mcp_server` y `multiuav_gcs`** y commitear los punteros de submódulos en `llm_planner_gcs`

## Planners

- [ ] **Emitir `tasks[]` en vez de `route[]`** (mip_planner + `MissionSchemaXYZ`): sin eso el flujo automático no tiene dependencias
- [ ] **Página de planning**: elegir el fin de misión (`landing_mode` fijo en 2); preview asíncrono
- [ ] **`builtin`**: probar líneas y áreas en el navegador; dibujar el contorno al marcar; rodear por dentro un área cóncava (hoy solo avisa); avisos del planner también en «Plan and fly» / ExtApp (hoy solo al log)
- [ ] **Callback y cancelación del planner**, protocolo `v1` (cuando haya un planner lento)
- [ ] **`mode_gimbal`**: ofrecer FREE en `mavlink` como en `psdk`; el sandbox de eve lo manda a drones sin gimbal

## Server — Misiones

- [ ] **Geofences no-fly** (2D, cualquier altura): validador, preflight y planners (hoy se dibujan y avisan al entrar o salir)
- [ ] **ExtApp (acordar)**: lat/lon cruzadas en `/drones/mission/start`; no se le avisa de error, rechazo ni vencimiento; sin reintento; `all ok` a lo rechazado
- [ ] **Schedules**: volar `autoLaunch`, replan y aprobación; `far` no se puede saltar; un plan lanzado a mano sale `manual`
- [ ] **Velocidad por waypoint en el M300**: medir qué tramo controla y confirmar `use_local_cruise_vel`
- [ ] **`wp_acceptance_radius`** en los modelos de ala fija / VTOL
- [ ] **Separación y terreno con datos reales**: falsos positivos, `INSPECTION_DWELL`, opentopodata con y sin internet
- [ ] **DEM local** (offline, más resolución que 25 m) compartido entre validador y 3D; chequear el ascenso de despegue
- [ ] **Colisiones respetando el grafo de tareas**: comparar tramos paralelos en todo su largo; reservas 4D con esperas
- [ ] **Gate de energía**: `min_takeoff_battery` por modelo y override en el flujo automático; `low_battery` por modelo
- [ ] **UAV caído o sin batería**: reanudar/reasignar la tarea, avisar al LLM, el dron sigue volando tras `battery_low`
- [ ] **Sin evento por `failsafe`** de telemetría
- [ ] **Replanificación determinista** en el server, expuesta al LLM por MCP (achica `planner.md`)
- [ ] **Abort y Pause** como commands compuestos del server, con estado `paused`
- [ ] **Leer parámetros por MAVLink** para verificar el device model

## Server — Comandos, chat, comunicaciones

- [ ] **Gimbal DJI**: verificar ejes en OSDK y si el comando psdk sale espejado (probar antes de tocar)
- [ ] **Commands**: límites de Takeoff y MoveRelative, límites de gimbal en el cliente, params `SUPUESTO` contra los .srv
- [ ] **Preconditions por estado** (Arm, Takeoff)
- [ ] **Chat**: probar fallos reales de MCP y proveedor; sellar planes sin `inject`; errores del LLM por tipo; turnos tras reinicio
- [ ] **MQTT con broker y dron reales**: LWT, comando PX4 de punta a punta, heartbeat de GCS
- [ ] **`mqtt_client`**: compilar, probar y pushear `bridge.cmd`; ACL, NTP, sobre sin `ts`
- [ ] **MAVLink serie (SiK)** y enlace por device
- [ ] **Radio**: umbrales con vuelo real, ver `LinkChip` en navegador, `ping` en la imagen `node:20`, historial

## Server — Arquitectura

- [ ] **Renombrar `category` → `interface`** (DB, API, cliente, MCP, prompts), con los slots de posición
- [ ] **Datum de altitud GNSS vs RTK** e histéresis al volver el RTK
- [ ] **Robofleet con los mismos topics que ROS** → borrar `simulationFB` y `decodeFbMsg`
- [ ] **Refactors**: migraciones versionadas, repository layer, errores HTTP consistentes, editor de categorías sin perder comentarios

## Client

- [ ] **Eventos sin tarea**: `Event` no guarda `taskId`; el reporte de misión los reparte por hora y uno del borde puede caer en otra tarea
- [ ] **Device**: toast de ACK con Gimbal; probar GPS, actitud (signos en DJI) y RADIO_STATUS con equipo real
- [ ] **Altura con PX4 sin home**: `VehicleLocalPosition` se guarda en NED y `localposition` es ENU: la altura sale negativa y no hay alerta
- [ ] **Mapa y 3D**: relieve en 2D, batimetría, marcador de waypoint de inspección, icono `rover`, GLB para los genéricos
- [ ] **`markersbase` → `bases`** (contrato WS y YAML, en un commit)
- [ ] **Reasignar `deviceModel`** al subir un modelo nuevo

## Flota y lado dron

- [ ] **M300 OSDK**: el nodo WaypointV2 ignora `mode_gimbal` y no manda pitch 0
- [ ] **Translation node de PX4** en SITL con PX4 1.15 (`infra/external.md`)
- [ ] **Infra**: repos `MUAV_*` en `external.md`, imagen `muavgcs:ros1` vs `noetic`, compilar `ardupilot-sitl`
- [ ] **Configurar unidades**: `vtol_1` → `standard_vtol`, capacidades opcionales (`gimbal`, `camera`, `rtk`, `lidar_3d`)
- [ ] **Verificar los datos físicos** de los device models DJI (hoy copiados, iguales para todos)
- [ ] **Interfaz `sjtu`** contra el simulador
- [ ] **PX4: publicar la actitud del gimbal** (uXRCE-DDS y `mqtt_client`)
- [ ] **`mqtt_client`: publicar los slots `gps` y `attitude`**: sin ellos el detalle de un PX4 por MQTT los muestra vacíos

## Pruebas en SITL / hardware

- [ ] Latencia y escalabilidad con 1–8 UAVs
- [ ] PX4: gimbal (yaw, cuaternión, manager v2), pausa/resume, `stay` en ala fija; MQTT de punta a punta
- [ ] DJI: gimbal absoluto, `wp_reached` en CATEC/DJI, estado y eventos WaypointV2 por PSDK
- [ ] `/get_plan` de `planning.js`: confirmar la referencia de altura

## BAJO — sin unidad que lo use todavía

- [ ] ArduPlane, VTOL por ROS, USV/UGV (`flightPhase`, MAVLink sin takeoff), cooperación UAV↔USV
