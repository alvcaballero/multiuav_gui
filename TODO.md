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

- [ ] **Supervisión de misiones, fallos y relevo**: plan activo en `docs/plans/mission-supervision.md`
- [ ] **Monitor (fase 6)**: probarlo en vivo (eve + MCP + SITL), aviso en la UI de una aprobación suya, comparar `agent_assessment` con `mission_order`
- [ ] **Obstáculos, probar en SITL** (`px4_ros2`): si `DO_REPOSITION` saca al nodo offboard, si éste retoma solo, y si su evitación sigue actuando
- [ ] **Obstáculos, falta**: saltar waypoint (ninguna interfaz tiene el comando)
- [ ] **ExtApp (acordar)**: lat/lon cruzadas en `/drones/mission/start`; no se le avisa de error, rechazo ni vencimiento; sin reintento; `all ok` a lo rechazado
- [ ] **Schedules**: volar `autoLaunch`, replan y aprobación; `far` no se puede saltar; un plan lanzado a mano sale `manual`
- [ ] **Velocidad por waypoint en el M300**: medir qué tramo controla y confirmar `use_local_cruise_vel`
- [ ] **`wp_acceptance_radius`** en los modelos de ala fija / VTOL
- [ ] **Separación y terreno con datos reales**: falsos positivos, `INSPECTION_DWELL`, opentopodata con y sin internet
- [ ] **DEM local** (offline, más resolución que 25 m) compartido entre validador y 3D; chequear el ascenso de despegue
- [ ] **Colisiones respetando el grafo de tareas**: comparar tramos paralelos en todo su largo; reservas 4D con esperas
- [ ] **Gate de energía**: `min_takeoff_battery` por modelo y override en el flujo automático; `low_battery` por modelo
- [ ] **UAV caído o sin batería**: avisar al LLM; el dron que vuela sigue su ruta tras `battery_low` (no se le ordena nada)
- [ ] **Relevo, plan B**: pedir al planner solo los objetivos que faltan (`requestPlanning` + `target_id`, enlazado al padre)
- [ ] **Replanificación determinista** en el server, expuesta al LLM por MCP (achica `planner.md`)
- [ ] **Abort y Pause** como commands compuestos del server, con estado `paused`
- [ ] **Leer parámetros por MAVLink** para verificar el device model

## Server — Comandos, chat, comunicaciones

- [ ] **Gimbal DJI**: verificar ejes en OSDK y si el comando psdk sale espejado (probar antes de tocar)
- [ ] **Commands**: límites de Takeoff, límites de gimbal en el cliente, params `SUPUESTO` contra los .srv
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

- [ ] **UI de supervisión**: probar en el navegador con SITL (órdenes, decisión de fallo, relevo, obstáculo)
- [ ] **Abort de una tarea cerrada**: el server no expone `isHolding` ni las misiones cerradas con drones en el aire; tras recargar no hay botón
- [ ] **Eventos sin tarea**: `Event` no guarda `taskId`; el reporte de misión los reparte por hora y uno del borde puede caer en otra tarea
- [ ] **Device**: toast de ACK con Gimbal; probar GPS, actitud (signos en DJI) y RADIO_STATUS con equipo real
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

- [ ] PX4: gimbal (yaw, cuaternión, manager v2), pausa/resume, `stay` en ala fija; MQTT de punta a punta
- [ ] DJI: gimbal absoluto, `wp_reached` en CATEC/DJI, estado y eventos WaypointV2 por PSDK
- [ ] `/get_plan` de `planning.js`: confirmar la referencia de altura

### Pruebas para la tesis

- [ ] **Escalabilidad y latencia de la GCS en SITL (Cap. 3, T10)**: medir latencia de telemetría, RTT de comandos y CPU/RAM del servidor escalando 1–8+ UAVs
- [ ] **Misión heterogénea con grafo de tareas (Cap. 3/7, T8)**: ejecutar en Gazebo/SITL una misión coordinada USV + UAV con `depends_on` (AEROSUB) verificando una sola tarea activa por vehículo
- [ ] **Pérdida y recuperación de enlace (Cap. 3/7)**: probar en SITL desconexión GCS–UAV y GCS–CC durante misión precargada (continuación autónoma, pausa de telemetría, timeout y aviso al CC)
- [ ] **Pruebas de propiedades del gate 4D (Cap. 4, T2b–T2e)**: contrastar `collisionDetector.js` con miles de pares de tramos y obstáculos (cilindro/prisma/OBB) frente a la forma cerrada y la cota de discretización (0 falsos negativos)
- [ ] **Escalabilidad, ablación y cruce VRP del gate (Cap. 4, T2/T0)**: curvas de tiempo de `validate_mission` frente a UAVs/tramos/obstáculos, ablación frente al gate sin energía ni cota, y validación de las misiones VRP guardadas
- [ ] **Flujo de punta a punta bajo `eve` (Cap. 5, T6)**: probar en vivo operador → `planner`/`planner_sandbox`/`planner_tools` → aprobación de vuelo → gate → plan mostrado y cargado en la GCS
- [ ] **Banco T12 y escalabilidad LLM (Cap. 5, T0/T1b/T6/T7)**: lanzar tandas reproducibles (tag, hash de prompt, `mip_config`, ≥2 LLMs) para P-plan/P-tools/P-code/P-spec y pruebas de 8/16/24/32 torres
- [ ] **Degradación ante fallo de LLM/MCP (Cap. 5)**: provocar fallos reales, timeouts o salidas inválidas del proveedor o `mcp_server` y medir el tiempo de degradación segura al operador o a reglas rápidas (sin colgar la GCS)
- [ ] **Desconflicto estratégico 4D (Cap. 6, T15)**: medir en simulación reservas de espacio-tiempo (retardo vs. retardo + altura vs. sin desconflicto/prioridad fija): tiempo de cómputo y 0 conflictos residuales
- [ ] **Eventos en vuelo y replanificación residual (Cap. 6, T13b/T14)**: inyectar en SITL UAV caído, batería baja, tarea nueva del CC y cambio de objetivo; medir % resuelto sin LLM, tiempo de recuperación, chequeo de frescura del estado y misión completada frente a replanificar desde cero
- [ ] **Evitación reactiva a bordo (DWA) con la GCS en SITL (Cap. 7, T3/T16)**: medir por UAV contra obstáculos no mapeados (cuasi-colisiones, desvío, sobrecoste) y, al existir T16, el gancho parar-y-consultar en inspección frente a tránsito y timeout sin operador
- [ ] **Validación integrada SITL y campo (Cap. 7, T8/T9)**: flujo completo NL → gate → ejecución multi-UAV (y USV+UAV si hay campaña AEROSUB) en SITL y vuelo real, midiendo la brecha simulación-realidad (latencias, error de seguimiento ε, consumo real de batería)

## BAJO — sin unidad que lo use todavía

- [ ] ArduPlane, VTOL por ROS, USV/UGV (`flightPhase`, MAVLink sin takeoff), cooperación UAV↔USV

## Desarrollo a futuro — decidido no trabajarlo ahora

- [ ] **Geofences no-fly** (2D, cualquier altura): validador, preflight y planners (hoy se dibujan y avisan al entrar o salir)
