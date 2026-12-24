# TODO

El ÚNICO backlog de `multiuav_gcs/` (server, client y lo que el GCS necesita del dron). Reglas en `CLAUDE.md` ›
Docs y backlog: lo terminado se borra (queda en `git log`), un plan cerrado no guarda pendientes, nada de TODO
gitignored. Decisiones y porqués: `docs/decisions/`. Planes activos: `docs/plans/`.

Triage contra el código: 2026-10-26. Las rutas son relativas a `multiuav_gcs/`.

---

## CRÍTICO — Seguridad de vuelo

- [ ] **Probar en SITL / navegador lo de "misión inválida" y "no borrar volando"** (Server + Client)
  - La carga de una misión a PX4 espera el veredicto (`MISSION_CURRENT.mission_state`, `MavlinkServer._awaitMissionVerdict`)
    y falla si es `NO_MISSION`: probado solo con un enlace falso (`test-mavlink.js`). Con PX4 SITL: cargar una misión
    que PX4 rechaza al juzgarla (VTOL sin aterrizaje final, `MIS_TKO_LAND_REQ=2`) y ver que la carga falla con el
    motivo; que una válida pase sin demora; y cuánto tarda en un PX4 real (hoy espera hasta 5 s si no contesta)
  - `DELETE /devices/:id` da 409 con el device armado o en vuelo (probado con stubs, `test-device-delete-guard.js`) y
    `StatusCard` lo deshabilita en el menú "More": sin probar en el navegador

- [ ] **Probar KillMotors en SITL** (Server)
  - `COMPONENT_ARM_DISARM` 21196 (`server/models/commands/mavlinkCommand.js:68`) nunca se probó en vuelo, en
    ninguno de los dos firmwares. Es el comando de emergencia

---

## ALTO — Cabos sueltos de la planificación por vehículo

- [ ] **Cargar `battery.flight_time_min` real en cada modelo de device**
  - El campo existe (`schemas/zod/deviceModel.js`) y el planner_sandbox lo usa para su presupuesto de vuelo
    (`llm_planner_gcs/docs/insem/temas-abiertos.md` › T18, T19). Hecho: `dji_M300` (55 min, ficha de DJI sin carga
    útil). Faltan los demás, que vuelan con los 40 min por defecto. Hay que sacarlo de la ficha del fabricante
    (`dji_M210`, `dji_M600`, `x500`, los VTOL y los demás aéreos)
  - Probar en SITL una misión con `min_battery`: el `taskDispatcher` tiene que dejar la tarea en
    `Esperando batería` y despacharla sola cuando la telemetría llegue al % pedido

- [ ] **Commitear los punteros de los submódulos en `llm_planner_gcs`**
  - `planners/Smart-Flies-MUAVPlanner` (`96e7733`), `mcp_server` (`d5c9f7d`, ya en su `main`, sin push: 14 commits
    adelante de `origin/main`) y `multiuav_gcs` están modificados en el repo raíz sin commitear
  - Smart-Flies ya tiene commiteado el `missionProfile` por dron (solo `.gitignore` queda sucio en su repo) y el GCS
    ya lo manda (`models/planners/plannerSupport.js`). Falta pushear `mcp_server` y commitear los tres punteros

- [ ] **Probar un request real GCS → Smart-Flies con `vehicle`**
  - Los tests de Smart-Flies pasan (`uv run pytest tests/`, 35) pero nunca se corrió el camino completo: el request
    real ahora lleva `missionProfile` por dron y el planner escribe solo esas claves. Lo que sí se probó: la salida de
    Smart-Flies, generada con el perfil real de cada interfaz, pasa `missionValidator` (OSDK, PSDK, MAVLink PX4,
    `v1`, `px4_ros2`); sin el perfil fallaban MAVLink, `v1` y `px4_ros2` en un dron sin gimbal
  - Un dron MAVLink o `v1` con gimbal pasaría hoy a Smart-Flies si cumple el manifiesto (camera + gimbal): conviene
    una misión real sobre uno de ellos
  - Para probarlo sin volar: `POST /api/missions/preview` (o "Plan (preview)" en la página de planning) corre el
    camino completo y devuelve el plan con lo que dice el validador, sin crear misión ni mandar nada a un dron

- [ ] **Página de planning: lo que quedó tras la revisión** (`client/src/pages/PlanningPage.jsx`, `components/planning/`)
  - El modo de fin de misión no se elige: `buildPlannerRequest` fija `landing_mode = 2` (aterrizar). Si hace falta
    otro (volver a casa, quedarse en vuelo), es un setting del tipo de misión en `config.yaml`, y `BaseSettings`
    solo dibuja campos numéricos (un `select` necesita desplegable)
  - "Plan (preview)" deja la petición HTTP abierta hasta que el planner contesta (hasta su `timeoutS`, 120 s): con un
    proxy o un planner lento conviene que sea asíncrono (id + consulta)
  - Enviar el plan visto en el preview sigue siendo el paso manual del editor (Load + Command); falta un botón "enviar
    este plan" si se quiere sin pasar por el editor

- [ ] **Planner interno (`builtin`): lo que le falta** (`models/planners/builtin/`)
  - El mapa no arma un sobrevuelo con todos los tipos de objetivo: el tipo 4 es `type: object` (un punto por
    objetivo). Para sobrevolar una línea (`path-object`) o un área hace falta que el cliente deje elegir el tipo
    del objetivo; el planner ya trata cada grupo como un bloque ordenado
  - Sin aviso de autonomía: ni `physics` ni `battery` del modelo traen una autonomía en minutos. Hoy no avisa si la
    ruta no entra en la batería (`settings.battery_level` ni se mira)
  - Sin 2-opt por dron: es la mejora barata si el vecino más cercano se queda corto
  - Nunca se voló una misión real con él (solo `missionValidator` sobre 5 interfaces); falta una en SITL, que
    confirme también el último waypoint sobre la base (a la altura de trabajo, no a la de despegue: decidido así)

- [ ] **Planners: callback del planner y cancelación** (`models/planners/`, `docs/decisions/planner-api.md` › Protocolo `v1`)
  - Hoy el GCS pregunta cada 10 s (`planRunner`) y cancelar una misión que se está planificando solo deja de
    esperar: el planner sigue calculando. Falta que el planner avise cuando termina (callback) y un `DELETE` que
    le diga que pare
  - Hacerlo cuando aparezca un planner lento (minutos) o que deba avisar por su cuenta: con Smart-Flies y el
    `builtin` el polling alcanza
  - El protocolo `v1` (planner que se describe solo: `/v1/manifest`, `/v1/plans`) está diseñado y sin implementar;
    entra con el primer planner que lo hable. Siguen sin decidir si un planner externo puede registrar tipos de
    misión propios y si el `builtin` puede volver a otra base que la de salida

- [ ] **MAVLink podría mover el gimbal por waypoint, como `psdk`**
  - `psdk` ofrece solo `mode_gimbal` FREE (lo que hace WaypointV2); `mavlink` podría hacer lo mismo con
    `DO_MOUNT_CONTROL`. Hoy el perfil `mavlink` no tiene `mode_gimbal` y Smart-Flies lo omite

- [ ] **eve: el asistente delega en el planner sandbox viejo** (eve repo)
  - Delega en `subagents/planner_sandbox` (emite `route[]`, sin dependencias); el que emite `tasks[]`
    (`agents/planner_sandbox`) es un agente de prueba
  - Su `DEFAULT_PARAMS` lleva `mode_gimbal: 0`, que el validador del GCS rechaza en un dron sin `gimbal`

- [ ] **Los planners emiten `route[]`, no `tasks[]`** (mip_planner + mcp_server)
  - `mip_planner/core/planner.py:603` y `MissionSchemaXYZ` (`mcp_server/src/schemas/missions.ts:76`): el flujo
    automático no tiene dependencias entre tareas hasta que emitan `tasks[]`

---

## Server — Misiones

- [ ] **Probar en el navegador el modelo solicitud → plan → misión** (Client). Por la API ya voló en PX4 SITL
  - Dibujar un plan, cargarlo y comandarlo; volver a cargarlo sin editarlo (el mismo `planId`) y editado (plan nuevo)
  - El reporte de una misión automática (solicitud y sus devices) y el de una manual

- [ ] **`POST /missions/requests` responde `200 "all ok"` a una solicitud rechazada** (Server, acordar con ExtApp)
  - Pasa cuando no hay bases asignadas o dispositivos disponibles (`requestPlanningModel.request` devuelve
    `status: 'ERROR'` sin `error`, y el controller solo mira `error`). Tampoco devuelve nunca el `requestId`, así que
    quien pide no puede seguir su solicitud

- [ ] **Agenda y aprobaciones: lo que queda** (Server, `models/mission/missionAgenda.js`)
  - Sin probar contra el servidor real ni SITL: solo tests con reloj inyectado
  - Un vehículo que llega en barco al punto de despegue no tiene cómo saltarse `far`: el preflight lo rechaza hasta
    que esté a menos de `PREFLIGHT_MAX_DISTANCE_M` (o se apaga la comprobación para todos)
  - El plan de una solicitud que se lanza a mano (`/plans/:id/launch`) sale como `manual`: ExtApp no se entera
  - `POST /missions/schedules/:id/confirm` no acepta `replaceLoaded` ni el override de batería
  - `autoLaunch` se acepta de cualquiera que llame a `POST /missions/requests`, un agente LLM incluido, y
    `ALLOW_LAUNCH_AUTOMATIC_MISSION` viene activado: decidirlo ANTES de añadir `scheduledAt` al MCP
  - El "Launch" del cliente lista una misión cargada o una batería baja, pero no ofrece seguir adelante

- [ ] **El MCP carga y arranca misiones sin crear una `Mission`** (MCP + Server)
  - `load_mission_to_uav` lee el plan y manda el comando `LoadMission` suelto, y `start_mission` manda
    `CommandMission`: el dron vuela, pero no hay misión, tareas, seguimiento ni reporte
  - Pasarlos a `POST /missions/plans/:id/load` y `POST /missions/:id/command`. Cambia lo que
    reciben (hoy `deviceId`: un plan puede tener varios), así que toca también los prompts, la guarda de movimiento y
    la aprobación del operador

- [ ] **Verificar en el M300 qué tramo controla la velocidad por waypoint**
  - Regla del GCS: `wp[i].speed` es la velocidad del tramo `wp[i-1] → wp[i]` (sin ella, `idle_vel`; no se arrastra).
    En los encoders DJI (PSDK, `ConfigMission` de ROS1) está ASUMIDA, sin probar en hardware
  - Prueba: misión de 4 waypoints a 3 → 10 → 3 m/s y medir la velocidad de cada tramo. Si DJI la aplica al tramo que
    SALE del waypoint, desplazar las velocidades en uno en `missionEncodePsdk.js` y `missionEncodeConfig.js`
  - En la misma prueba, confirmar `use_local_cruise_vel` en vuelo. Ya se corrigió según el header del PSDK
    (`dji_waypoint_v2_type.h`: 0 = usar la velocidad del waypoint, 1 = la de la misión): el encoder escribía 1 para
    usarla. Si el M300 vuela a `idle_vel` en el tramo de 10, el header miente: volver a invertirlo

- [ ] **Probar en el navegador el diálogo de warnings al cargar** (Client)
  - `POST /missions/plans/:id/load` ya responde `warnings` y `useLoadMission` los muestra en un diálogo tras cargar (sin los de
    batería baja de las raíces, que se preguntaron antes). Sin probar en el navegador: una misión con un dispositivo
    inexistente, y que Menu y Navbar lo muestren una sola vez. Las otras vías de carga (flujo automático, MCP) no los
    muestran: el warning solo queda en la respuesta

- [ ] **Validar mientras se edita** (con debounce) y marcar el waypoint con error dentro del editor (Client)
  - Hoy: lista de problemas + click

- [ ] **Poner `wp_acceptance_radius` en los device models de ala fija / VTOL**
  - El campo ya existe (`device_models/*.yaml`, m) y `missionWpTracking` lo lee; sin él cae a `WP_ACCEPTANCE_RADIUS_M`
    (2). Falta el valor de cada ala: ninguno lo declara todavía. Un número razonable sale de `limits.min_turn_radius`
    (`standard_vtol`: 19.2 m) y de una misión real, no se adivina

- [ ] **Colisiones respetando el grafo de tareas**
  - Colisión 2D/3D según el dominio; el desvío vertical (`detourGenerator`) solo para vehículos aéreos
  - El tiempo detenido es una estimación: `action.stay` explícito (siempre) + `INSPECTION_DWELL` (3 s) en CADA
    waypoint de una tarea con `params.mode_trace` 1 o 2 (los modos "+stop"); con 0, 3 o sin `mode_trace` no suma
    nada, ni por foto ni por gimbal. Medirlo en vuelo real y ajustar la constante
  - Entre dos tramos EN MOVIMIENTO el tiempo solo se compara en el punto de máximo acercamiento (±`TIME_WINDOW`); un
    dron detenido sí se compara por todo su intervalo `[arrive, depart]`. Dos UAVs
    que vuelan en paralelo a menos de `SPATIAL_THRESHOLD` durante un tramo largo se miran en un solo instante
  - Terreno (`server/models/mission/missionSafety.js`): lo corren el validador de misiones (todo lanzamiento,
    `/check`, preview) y `POST /missions/validate` (XYZ, necesita `global_origin`). Del `/validate` falta probar con
    el planner_sandbox real: que el gate de eve lea `terrain` / `valid` y que la espera del proveedor no lo alargue
  - El terreno usa opentopodata `eudem25m` (solo Europa, 25 m: una torre o un árbol no aparecen). Falta un proveedor
    local (teselas o GeoTIFF) para offline y más resolución: es una entrada más en `models/terrain/terrainProvider.js`
    (`PROVIDERS`). Misma decisión que el DEM del mapa 3D, ver "Elevación del terreno en el mapa y en el 3D"
  - Sin chequear: el ascenso desde el punto de despegue (se mira el primer waypoint, no el suelo bajo los primeros
    metros) y la rampa de los modos que no vuelan en línea recta
  - **Pruebas a hacer** (los tests unitarios usan proveedores falsos: nada de esto se probó con datos reales)
    - Falsos positivos de la separación: ahora es un ERROR que bloquea. Pasar por `POST /missions/check` planes reales de
      Smart-Flies con 2+ drones (p. ej. dos drones sobre la misma torre) y contar cuántos dan ERROR `separation`. Si
      bloquea misiones que eran seguras, bajarlo a warning o ajustar `SPATIAL_THRESHOLD` / `TIME_WINDOW`
    - Dwell y velocidad contra el vuelo real: volar en SITL (`pnpm test:e2e:vtol`, ULog) una misión `mode_trace` 1/2 y
      comparar el tiempo estimado en cada waypoint con el real; ajustar `INSPECTION_DWELL` (3 s) y la velocidad constante
    - opentopodata con internet, en Europa: una misión sobre terreno conocido (una ladera) y comprobar que el clearance
      calculado coincide con la realidad; probar `min_terrain_clearance` distinto de 5 por misión
    - opentopodata sin internet, fuera de Europa y con `NO_ELEVATION=true` / `TERRAIN_PROVIDER=none`: que la misión cargue
      y el editor muestre "terrain was NOT checked" (no 0 ni silencio)
    - Tiempo de carga con una misión grande (~300 puntos = 4 pedidos a 1/s): ver si la carga (`/missions/plans/:id/load`) y el botón Validate
      del editor se sienten lentos, y si la API pública corta por límite diario (devuelve error → warning)
    - Una torre o un árbol cerca del camino: el DEM de 25 m no los ve. Probar una inspección pegada a una torre en
      ladera con clearance 5 m y ver si hay falso negativo; decidir si hace falta un margen mayor o un DEM mejor
    - Despegue en una ladera o en una meseta con el dron real/SITL: que la elevación del primer waypoint sea de verdad la
      del punto de despegue (home) y no un waypoint desplazado
    - Dron con 2 tareas en cadena: que el home sea el de la primera tarea (grafo) y no el de la segunda
    - El perfil de elevación del mapa (`POST /map/elevation`) tras pasar al proveedor: que siga dibujando, con más de 99
      puntos (paso a 1 pedido/s) y con `status: warning` cuando no hay datos
    - `POST /missions/validate` con una misión XYZ del gate del planner_sandbox: ya mira terreno (con `global_origin`);
      probarlo con datos reales, y que `ENUToGeodetic` con un `global_origin.alt` distinto de 0 no corra la altura relativa

- [ ] **Avisos al sistema externo (ExtApp): lo que falta acordar con ellos** (Server)
  - **Latitud y longitud salen cruzadas** en `/drones/mission/start` (`ExtApp.startRoutes`: `latitude: pos[1]`, y `pos` es
    `[lat, lon, h]`). Es así desde 2023: confirmar si el otro lado ya lo compensa antes de tocarlo
  - Una misión que termina en `error` o `cancelled`, y una solicitud rechazada o sin plan, no avisan nada: el sistema
    externo queda esperando. Falta saber qué `resolution_code` espera para un fallo (solo se conoce el 0)
  - Tampoco se le avisa de una solicitud cuyo plan espera a una persona (`MissionSchedule`) y vence (`missed`), se
    cancela o falla al lanzar: solo oye `start` cuando despega
  - `finish_errors` (algo no voló) avisa 0, igual que una misión completa
  - `media` no sale si lo último que pasa en la misión es una tarea que falla cuando las otras ya cerraron: solo
    `endTask` la manda
  - Un aviso que falla se loguea y se pierde: sin reintento

- [ ] **Gate de energía antes de ejecutar** (Server)
  - Hoy `batteryLevel` solo viaja al planner externo como `settings.battery_level` (`server/models/mission/requestPlanning.js`);
    `missionValidator.js` no valida energía: nadie comprueba que la misión alcance con la batería actual
  - Falta un modelo de consumo por vehículo (device model) y un check en el validador: estimar energía por ruta
    (distancia, velocidad, altura) contra `batteryLevel` más reserva de retorno a base
  - **Decisión:** dos chequeos en `missionValidator.js`, ambos ERROR que bloquea el lanzamiento:
    (1) umbral mínimo de batería para despegar, configurable por device model; (2) modelo de energía por ruta con los
    datos físicos del device model + reserva de retorno a base. Los dos se pueden omitir tras una confirmación
    explícita del usuario (flag en el request de lanzar, no un setting global; el LLM nunca lo manda solo)
  - **(1) hecho** (`batteryProblems`, ver `server/CLAUDE.md` › `BATTERY_MIN_TAKEOFF_PERCENT`): ERROR al cargar la
    tarea en el dron, WARNING al planificar; override solo por `POST /missions/plans/:id/load?allowLowBattery=true`. Falta:
    - El diálogo "Take off anyway" del cliente (`useLoadMission`) NO se probó en el navegador. Solo cubre las raíces
      (las dependientes se re-chequean al despacharse) y los dos "Load" de la pantalla principal; el planning
      (`planAndFly`) y el flujo de `POST /missions/requests` no tienen diálogo ni override
    - Ningún device model declara `min_takeoff_battery` todavía: todos usan 30 %. Ponerlo por modelo con la química/capacidad real
    - Sin override en el flujo automático (planner / ExtApp / LLM): un dron bajo bloquea la tarea, sin salida. Ahora
      también un 0 % (la caché arranca en `null`, así que un 0 es una lectura): un simulador o un bridge que publique
      0 % fijo no despega en automático. Probarlo con los SITL y simuladores que se usan (sjtu, ArduPilot, PX4)
    - El umbral de `battery_low` (20 %) sigue siendo global, aparte de este
  - **(2)** después de "Verificar los datos físicos de los device models" (un dato falso estima mal sin avisar)

- [ ] **Reservas espacio-tiempo entre UAVs (desconflicto 4D)** (Server)
  - Hoy `findInterRouteCollisions` solo detecta cruces con tiempos estimados a velocidad nominal y `detourGenerator`
    desvía en el espacio. No hay reservas de celdas/tramos por ventana de tiempo ni resolución por retardo o espera
  - Depende de "Colisiones respetando el grafo de tareas": los tiempos tienen que contar `depends_on`

- [ ] **`battery_low` y `connection_lost`: lo que quedó** (Server + Client)
  - Ya se emiten (`positionReducers.js`, `DeviceHealthMonitor`), con test. Falta el umbral de batería POR DEVICE MODEL:
    hoy es uno global (`BATTERY_LOW_PERCENT`, 20) y el reducer es puro, no conoce el modelo; hay que pasárselo
  - Nada probado en el navegador: el snackbar de ambos y que `connection_lost` suene la alarma (se trata como `error`)
  - `connection_lost` no distingue "se cayó" de "el server arrancó y lo encontró ONLINE en la DB con `lastUpdate` viejo":
    tras un reinicio sale un evento por cada device que estaba ONLINE
  - Sin evento de vuelta (`connection_restored`) ni por `failsafe` de telemetría (`msgDecode.js:159,424`)
  - Hay dos umbrales de batería distintos hardcodeados en el cliente (ver "Semáforo de estado")

- [ ] **El dispatcher contiene un UAV caído o con batería baja: lo que quedó** (Server + Client)
  - Hecho (`taskDispatcher._onDeviceEvent`, ver `server/CLAUDE.md` › Dispatcher): la tarea en vuelo pasa a ERROR con el
    motivo y las dependientes quedan bloqueadas en `init`. Solo cubre la tarea en `RunningMission`: una en carga o en
    comando falla sola por su timeout, y `stopMission` / `return2home` son inalcanzables (nada les manda eventos)
  - **No hay cómo reanudar**: la tarea queda en ERROR (terminal) y la misión en `running` hasta que alguien la cancele.
    Falta la acción de reanudar/reasignar (relanzar la tarea en el mismo dron al volver, o en otro). Sin eso "bloqueadas"
    es solo "no se saltan"
  - Falta el punto (3): avisar al chat/LLM. Hoy el evento llega al snackbar y a `GET /events`, pero no se empuja a la
    conversación ni a un tool del MCP
  - `battery_low` cierra la tarea en el GCS pero el dron SIGUE volando la misión: el GCS la deja de contar y libera el
    dron, que otra tarea podría tomar. Conviene que el gate de batería (más abajo) impida lanzar sobre un dron con poca
  - El cliente no muestra "bloqueada" distinto de "esperando": ambas son `init`; solo el `errorMessage` lo diferencia
  - Replanificar sigue siendo cosa de un humano o del LLM (ver "Replanificación determinista")

- [ ] **Replanificación determinista en el server** (Server)
  - La reparación vive en el prompt de `planner.md` (CONFLICT RESOLUTION: loop validar→reparar, lote de 6, escalera
    de rungs) y solo cubre colisiones ANTES de ejecutar. No hay replanificación en vuelo ante un evento
  - Un reparador en código (reasignar tareas de un UAV caído, insertar retorno por batería) que el LLM solo invoque
  - **Decisión:** el reparador vive en el server del GCS (`server/models/collision/`, junto a `detourGenerator`) y se
    expone como tool al LLM por MCP (`mcp_server`). No va en el mcp_server: duplicaría la geometría de
    `collisionDetector`. Al entrar, `planner.md` se achica (§CONFLICT RESOLUTION pasa a "llamá la tool"); sincronizar
    `plannerFast.md`. Nunca reasigna ni dropea un target sin avisar (invariante R.4)

- [ ] **Leer los parámetros del vehículo por MAVLink** (`PARAM_REQUEST_READ`)
  - Para verificar el device model contra el vehículo real. Los números de geometría del `standard_vtol` son de
    PX4 SITL: un vehículo real con otros parámetros da avisos equivocados. Con eso la geometría en ala podría pasar
    de warning a error

- [ ] **Abort y Pause como commands compuestos del server** (Server + Client)
  - `client/src/pages/device/useMissionActions.js` encadena StopMission + ReturnHome y guarda `paused` en local:
    la UI y el LLM no ven lo mismo. Hace falta un command compuesto y un estado `paused` en la tarea

---

## Server — Comandos

- [ ] **Gimbal DJI: OSDK sin verificar, y el comando de psdk con la convención espejada**
  - Telemetría de psdk_ros2 arreglada: la interfaz declara `axes` + `yaw_frame: enu` y `msgDecode` los aplica
    (`dji_M300_PSDK.yaml`). Falta verificar el eje de cada ángulo en dji_osdk_ros (`/dji_osdk_ros/gimbal_angle`,
    hoy se lee como `x`=pitch, `y`=roll, `z`=yaw sin mapear)
  - **A REVISAR, puede ser el comportamiento normal.** El COMANDO de psdk (`psdk_wrapper/src/modules/gimbal.cpp:199-208`)
    hace `pitch` = −msg.pitch y, en modo absoluto, yaw = 90° − msg.yaw (convención ROS/ENU). `msgEncode.js`
    (`psdk_interfaces/msg/GimbalRotation`) manda el pitch y el yaw del dominio tal cual (pitch arriba-positivo, yaw desde
    el norte). Leído solo en el código, nunca probado en el dron: si el mensaje del wrapper ya espera esa convención de
    dominio por otro lado (otra capa, otra versión del wrapper), no hay bug. Hay dos copias del wrapper en la máquina
    (`M300/app_ros2/psdk_ros2` y `dji/psdk_ros2_wp2`): ver cuál usa el M300. Si es un bug, un `pitch: -30` apunta 30° hacia
    ARRIBA. Probar con el M300 (o el simulador) antes de tocar el encoder

- [ ] **Límites de los commands**
  - Los `# TODO límites` de Takeoff `altitude` y MoveRelative `dx/dy/dz/dyaw` en `server/config/devices/command_schema.yaml`
    (decisión del usuario)
  - Gimbal: ninguna interfaz declara `commands: { Gimbal: … }` y el cliente hardcodea -90/0
    (`client/src/pages/device/manualControl.js:15-16`): leerlos de `/api/commands/types`. Dos drones de la misma
    interfaz con gimbals distintos necesitan override por modelo o device

- [ ] **Verificar los params `SUPUESTO` contra los .srv**
  - `SetupCamera` (dji_osdk_ros/SetupCameraStream), `CameraFileList` (dji_osdk_ros/FileList), `UploadMission`
    (psdk UploadWaypointV2Mission) en `server/config/devices/command_schema.yaml`

- [ ] **Preconditions por estado** (diferido a propósito)
  - Arm solo desarmado, Takeoff solo en tierra. Hoy no hay nada en `models/commands/`

- [ ] **Migrar `attributes.action` viejos** (condicional)
  - Solo si un reporte empieza a agrupar o filtrar por `action`; hoy solo se muestra

---

## Server — Chat (orquestador legacy)

eve tiene su propio plan activo: `docs/plans/eve.md`.

- [ ] **Lo que sigue fuera del puerto de motores del chat** (Server)
  - `getChatHistory` llama a `EveOrchestrator.resumeChat` en TODOS los chats (no hace nada si no es eve) y
    `getSubAgentsStatus` mezcla `EveOrchestrator.listChildSessions` con `SubAgentManager.listSubAgents` (legacy): el puerto (`chatEngines.js`)
    no tiene `resume` ni `listChildren`. Se agregan cuando haya un tercer motor, no antes
  - `processMessage` sin `chatId` crea el chat con `MessageOrchestrator.createChat()`, o sea siempre legacy

- [ ] **Probar el chat contra un MCP y un proveedor reales que fallan** (P1)
  - Con fakes: el MCP que no está al arrancar se reintenta con backoff, un turno sin tools avisa, `executeTool`
    reintenta una vez, el deadline del turno (`CHAT_TURN_DEADLINE_MS`, 10 min) libera el lock. Sin probar: apagar el
    `mcp_server` en caliente, el `timeout` de los SDK (`LLM_REQUEST_TIMEOUT_MS`, 5 min: `timeout` en OpenAI y
    Anthropic, `httpOptions.timeout` en Gemini) contra la API real, y que un planner de 18 iteraciones entre en los
    10 min

- [ ] **Registro de corridas: lo que falta** (P3)
  - Guardado: `latencyMs` y `promptHash` por request (`ChatUsage`), duración, estado y tipo de error por tool
    (`ChatToolRun`, en `GET /chats/:id/usage`), agente + prompt de la corrida que guardó un plan
    (`MissionPlan.provenance`, vía el `inject` del subagente)
  - Falta: sellar un plan que NO pasa por `inject` (`POST /missions/plans` directo); guardar los
    errores del proveedor LLM por tipo (hoy solo los de tools); mostrarlo en el cliente

- [ ] **Tool loop y subagentes fire-and-forget** (P3)
  - No sobreviven a un reinicio (las aprobaciones sí, por la DB). Evaluar una cola persistente (sin exigir Redis)
    o reanudar turnos desde la DB al arrancar

---

## Server — MQTT

Decisiones y diseño del lado dron: `docs/decisions/mqtt.md`.

- [ ] **Probar la presencia LWT con un broker y un dron MQTT reales**
  - Un `offline` retenido marca el device OFFLINE al instante (`DeviceHealthMonitor.setPresence`) y solo una posición
    posterior o un `online` lo levanta: probado con un cliente falso. Falta ver que mosquitto publique el last will al
    matar el bridge del dron y que el chip del cliente cambie sin esperar el timeout

- [ ] **Probar un comando PX4 por MQTT de punta a punta** (Server + dron)
  - El lado GCS publica los `publishers` en `muav/<device>/cmd/<key>` (sobre `{id, ts, ttlMs, message, nan?}`; NaN como
    `null` + `nan` con JSON Pointers: `docs/decisions/mqtt.md` › Pieza 2b). El fork ya trae `bridge.cmd` (commit local
    `738cfb9`, ver `mqtt_client` más abajo), pero nada de esto corrió contra un broker real: falta ver con un SITL que un
    Gimbal (CONFIGURE y PITCHYAW, en orden) mueva el gimbal con las velocidades en NaN, y que un comando más viejo que
    `ttlMs` se descarte
  - El heartbeat de la GCS (`heartbeat:` de `px4_ros2`, que PX4 pide para armar con `NAV_DLL_ACT > 0`) solo lo publica
    el camino ROS: un dron por MQTT no lo recibe. Decidir si va por el mismo puente

---

## Server — MAVLink

Decisiones y mediciones en SITL: `docs/decisions/mavlink.md`.

- [ ] **Enlace por device y enlaces serie (SiK)**
  - Hoy los enlaces son del SERVER (`MAVLINK_LINKS`) y el vehículo se encuentra por sysid en cualquiera. Atarlo a
    un enlace serviría para rechazar un sysid que llegue por otro
  - Serie sin implementar (`links.js:29` lo rechaza) hasta tener las radios. Con ella: `UPLOAD_STEP_MS = 1500`
    fijo (`MavlinkServer.js:61`) dará timeouts por SiK (~1-2 KB/s); SiK multipunto; `serialport` en el Dockerfile

- [ ] **Detectar en runtime un vehículo dado de alta por ROS 2 y por MAVLink a la vez**
  - Documentado en `server/CLAUDE.md` › MAVLink Protocol; en el alta no se puede rechazar (un device ROS no guarda
    `systemId`). En runtime sí: el `system_id` de `VehicleStatus` de un device `px4_ros2` contra el `systemId` de los
    devices MAVLink online → warning una vez (`_warnOnce`)

---

## Server — Arquitectura

- [ ] **Enlace de radio (Ubiquiti): lo que quedó sin hacer**
  - Los umbrales de SNR (`linkQuality.js`: bueno ≥25 dB, regular ≥15, pobre debajo, histéresis 2 dB) son una primera
    aproximación: ajustarlos con vuelo real, a distancia, antes de creerle al color
  - `device.link` llega con el broadcast de 10 s (`DEVICE_UPDATED` periódico) y de inmediato solo al CAMBIAR de nivel:
    el SNR del chip puede ir 10 s atrasado. Si molesta, mandar el enlace por su propio batcher como las posiciones
  - Un solo AP (`RADIO_AP_HOST`). Con más de uno hay que poder indicar a cuál se asocia cada device
  - AirOS 8 de 2018 contesta SNMP v1 (v2c da timeout), por eso es el default; no probado en AirOS más nuevo ni en línea
    Wave/airFiber. La community va en `RADIO_AP_COMMUNITY`; con SNMPv3 habría que cambiar `ubiquitiSnmp.js`
  - Sin leer: CCQ (col. 6, vale 333 en AirOS 8 AC y no se sabe qué es), distancia (parece el mínimo del AP, no la real)
    ni los contadores de bytes (Counter64, SNMPv1 no los tiene)
  - Falta la mirada desde el otro lado: el radio del dron ve su propia señal (la potencia de tx es distinta en cada
    extremo). Haría falta un slot publicado por la companion (ROS/MQTT)
  - Ping a la computadora de a bordo (`hostPingMonitor.js`): sus umbrales (bueno <50 ms y ≤5 % de pérdida, regular
    <150 ms y ≤15 %) también son estimaciones. Es ICMP de iputils en Linux: verificar que `ping` exista en la imagen
    `node:20` de `compose.base.yaml` (no lo comprobé) y que el contenedor llegue a la red de los radios
  - El ping mide el camino hasta la companion, no la latencia de los comandos/telemetría que ve el piloto (ese
    número saldría del propio tráfico: heartbeat MAVLink, roundtrip de servicios ROS)
  - **Los dos chips no están verificados en el navegador** (`LinkChip` y `LatencyChip` de `StatusCard`, ni los tres
    campos de `DeviceIdentityEditor`): lo único probado contra hardware es la lectura del AP y el ping
  - Los chips viven solo en `StatusCard`. No están en la lista de devices (`DeviceRow`), ni en el mapa/3D, ni en la
    página del device: decidir dónde se quiere ver el enlace sin abrir la tarjeta
  - Sin historia: el nivel y el SNR no se guardan, solo queda el Event cuando el enlace es pobre o se pierde. Para
    correlacionar una caída de enlace con un vuelo (replay, reporte de misión) habría que muestrearlo como
    `positionHistorySampler`
  - Los umbrales están fijos en código (`linkQuality.js`, `pingStats.js`). Una antena omni y una direccional no
    deberían medirse igual: evaluar ponerlos por device model o por env
  - Costo del ping: un proceso `ping` por device cada 2 s, y los dos monitores llaman a `DevicesModel.getAll()` (una
    consulta a la DB) en cada tick. Con una flota grande, ICMP propio o compartir la lista de devices
  - SNMP v1 va con la community en claro: aceptable en la red aislada de los radios, no si el AP se expone

- [ ] **Renombrar `category` → `interface`**
  - `category` (`config/devices/interfaces/`, `Device.category`) es la INTERFAZ, el conjunto de mensajes + topics +
    encoders de un stack, nunca fue una categoría de dispositivo. NO reutilizar "categoría" para el tipo de vehículo
  - Toca DB (migración de columna), API, cliente, MCP y los prompts de los agentes, que todavía nombran categorías

- [ ] **Slots de posición satelital: nombres y datum**
  - El slot `position` (GNSS) y `position_rtk` se arbitran por `priority`/`fresh_ms` (`positionReducers.js`); cada
    fuente guarda su fix en `attributes.position_gnss` / `position_rtk`, pero el SLOT sigue llamándose `position`:
    renombrarlo junto con `category` → `interface`
  - ALTITUD: se toma tal como viene. RTK y GPS pueden estar en datums distintos (elipsoide vs MSL, ~50 m en
    España): al cambiar de fuente salta la altitud en el mapa 3D y en `missionSignals`. Verificar con M210/M300
  - Calidad del fix RTK: solo frescura + lat/lon 0; `NavSatFix.status.status` no se lee y no está verificado qué
    rellena el OSDK
  - Sin histéresis al volver el RTK: la posición salta. Si molesta, exigir N mensajes seguidos. El cambio de fuente
    NO genera Event a propósito (un chip en el cliente con `positionSource` sería mejor)

- [ ] **Robofleet con los mismos topics y mensajes que ROS/MQTT → borrar `simulationFB` y `decodeFbMsg`**
  - El bridge robofleet publica sus propios nombres (`/<uav>/configureMission`…): un M300 por robofleet necesita
    una interfaz aparte (`simulationFB`). Que publique los nombres de las interfaces (`'/<device>' + name`) y los
    `.msg` tal cual, como ya espera `decodeFbViaCategory`
  - Entonces: quitar el fallback `decodeFbMsg` (`models/flatbuffer/fbDecode.js:60`, `models/flatbuffer/FlatbufferServer.js:166-184`)
    y los nombres propios de `fbEncode.js`, borrar `simulationFB` y sacarlo de `dji_M300.interfaces`
  - Condición: que el warning de decoder legacy no aparezca con los devices reales. Nada verificado contra un
    device robofleet real (LoadMission por Flatbuffer, marco del `imu`, `velocity` ×0.01)

- [ ] **Editor de categorías**
  - Pierde los comentarios del archivo (`models/interfaces/interfaceStore.js:52` regenera el YAML)
  - No se puede crear una categoría desde la UI: `client/src/Navigation.jsx:100` no tiene ruta de alta y
    `client/src/settings/components/EditItemView.jsx:57` haría POST a `/api/category`, que no matchea `routes/category.js:17`
  - Nunca se probó en el navegador

- [ ] **Versionado de migraciones** (`server/common/sequelize.js`)
  - En cada arranque corren 4 migraciones de esquema (`common/migrations/`, idempotentes) y una lista de
    `ALTER TABLE ... ADD COLUMN` que detecta "ya aplicada" por el error. Cada feature suma una. Al menos una tabla
    `schema_version`, o Sequelize migrations

- [ ] **Repository layer para la DB**
  - Los models usan Sequelize directo (`sequelize.models.Device.findAll(...)`). `DeviceRepository`,
    `MissionRepository` con métodos nombrados: facilita testing y desacopla del ORM

- [ ] **Esquema de error HTTP consistente**
  - Mezcla `{ error: JSON.parse(...) }`, `{ error: string }` y status codes al azar. Un formato
    `{ success: false, error: { code, message } }` y un handler global en `middlewares/errorHandler.js`

---

## Client

- [ ] **Semáforo de estado por device** (Client + Server)
  - Umbrales de batería distintos: `DeviceRow.jsx:122-136` 30/70, `TelemetryGrid.jsx:99-100` 15/30
  - Un solo nivel rojo/amarillo/verde con batería, `telemetryWatchdog` stale/missing y altura fuera de límites
    (no existe: definir de dónde sale el límite)

- [ ] **RSSI / calidad de enlace** (Client + Server)
  - Nada implementado. MAVLink trae RADIO_STATUS (SiK): decodificarlo en `server/models/msgDecode.js` y mostrarlo.
    En ROS/DJI confirmar si el hardware lo publica

- [ ] **Telemetría extendida en el detalle** (Client + Server)
  - Satélites y fix GPS, presión, IMU, latencia: no llegan del server (`msgDecode.js`, `positionReducers.js`) ni se
    muestran en `TelemetryGrid.jsx`

- [ ] **Progreso de la misión en la barra superior**
  - `client/src/components/layout/menu/MenuCenterStatus.jsx` solo muestra nombre y estado; "WP x/total" solo se ve
    en el popover (`MissionDetailPopover.jsx:61-63`)

- [ ] **Probar en el navegador el toast del ACK** (Client)
  - El server encola cada ACK (`attributes.commandAcks`) y `useDeviceCommands` los procesa uno por uno, pero el hook no
    tiene test (el cliente no tiene runner): sin probar con dos `Arm` seguidos (el segundo debe volver a avisar) y con un
    Gimbal (CONFIGURE, luego PITCHYAW), ni en SITL ni en el navegador
  - Si varios ACK llegan en un mismo lote, el toast muestra solo el último (`setToast` pisa al anterior)
  - Un ACK que llega antes de que `send` termine de leer su respuesta (`pendingRef` aún sin armar) se pierde

- [ ] **Formato markers en red y YAML: `markersbase` → `bases`** (Client + Server)
  - El storage ya está separado (`server/models/markers/*.js`), pero la forma `{markersbase, elements}` sigue en
    `server/models/markers/markers.js:65-83`, `server/controllers/websocket.js:133`,
    `client/src/pages/PlanningPage.jsx:144-190`, `client/src/pages/Scene3DEditorPage.jsx:401`,
    `server/data/*.yaml` y lo que consumen planner y MCP. Todo en un commit (contrato WS)

- [ ] **Tránsito e inspección en el 3D y en el editor**
  - El mapa 2D ya dibuja punteado el tramo hacia un wp `type: transit` (`routesToLineFeatures`). Falta en
    `MapMissions3D.js` y `scene3d/scene/R3FMission.jsx` (partir la polilínea por `type`, línea dashed) y en el
    editor `MapMissionsCreate.js` (sigue con `routesToFeature`). Marcador distinto para los wps de inspección:
    pide una variante de icono por color de ruta (`map/core/mapInstance.js`)

- [ ] **Suelo 3D que siga a la cámara**
  - `client/src/scene3d/core/MapTileGround.jsx:81-100` (7x7) y `MapVectorGround.jsx` (5x5) cargan una grilla fija
    alrededor de `scene3d.origin`: pasados ~2.6 km el dron vuela sobre el vacío

- [ ] **Elevación del terreno en el mapa y en el 3D, y ver lo que está bajo el agua** (Client + Server)
  - Mapa MapLibre: hoy es plano. No hay fuente `raster-dem`, ni `setTerrain`, ni hillshade (`client/src/map/core/`,
    estilo en `martinStyle.js`). Falta una fuente de elevación (DEM) y activar el relieve en 3D con el pitch
  - Vista 3D (`scene3d/`): el suelo es plano (`MapTileGround.jsx`, `MapVectorGround.jsx`) y el agua un plano con
    textura (`R3FCanvas.jsx`, `textures.js`). Falta darle relieve a la malla con el mismo DEM, y que los
    waypoints, las rutas y los devices se asienten sobre el terreno (hoy la altura es relativa a un plano)
  - Bajo el agua: el plano de agua tapa todo. Para el UUV y los elementos sumergidos hace falta agua translúcida (o
    un corte) y batimetría para el fondo; los devices con `pos[2]` negativo hoy quedarían ocultos
  - Decidir de dónde sale el DEM y la batimetría: el servidor ya tiene una fuente de elevación detrás de un factory
    (`server/models/terrain/terrainProvider.js`, hoy opentopodata y `none`; la usan el perfil del mapa y el chequeo de
    terreno del validador). Un DEM propio (teselas o GeoTIFF) es una entrada más en `PROVIDERS`, y sirve a los dos.
    La batimetría es otro dato distinto del DEM terrestre
  - Hacerlo junto con "Suelo 3D que siga a la cámara" (la grilla de teselas) y "Consolidar la conversión geo↔XYZ"
    (la altitud pasa a depender del terreno)

- [ ] **Consolidar la conversión geo↔XYZ**
  - Helpers inversos locales en `client/src/pages/Scene3DEditorPage.jsx:50-75` y `:619-622` → a
    `client/src/scene3d/core/conversion.js`. Revisar los `MercatorCoordinate` directos de `MapMissions3D.js` y
    `MapMarkers3D.js` (ojo: unos usan Z relativa y otros absoluta)

- [ ] **Modelos 3D propios para los genéricos de cada tipo** (Client + Server)
  - `generic_multirotor`, `generic_flapping_wing` y `generic_ugv` (`server/config/devices/device_models/`) usan
    `model3d: dji_M300` como placeholder: un rover o un ala batiente sin modelo propio se dibuja como un multirotor
    en la vista 3D. `generic_usv` tiene el suyo (`tug_boat_aerosub`), `generic_vtol` usa el de `standard_vtol` y
    `generic_fixed_wing` ya tiene el suyo (`generic_fixed_wing/model.glb`: un rc_cessna simplificado de ~1k
    triángulos, hecho en Blender con las medidas del completo)
  - Falta un GLB por tipo (carpeta `generic_<tipo>/model.glb`) y apuntar el `model3d` ahí. Con licencia que permita
    redistribuirlo en el repo; si no, va a `server/data/device-models/`

- [ ] **Iconos del mapa por tipo de vehículo: pulirlos** (`client/src/map/core/preloadImages.js`)
  - `rover.svg` (ugv) es un dibujo simple hecho de relleno; falta uno de diseño
  - Sin verificar en el navegador: el vtol (viewBox cuadrado nuevo), el rover y un device de cada tipo en el mapa

- [ ] **Alta de device models desde la UI**
  - Hoy un modelo propio (privado o no) se copia a mano a `server/data/device-models/<key>/` y hay que reiniciar el
    server para que lo lea. Falta subir el `model.yaml` y el GLB desde la UI y recargar el catálogo sin reiniciar
  - Los devices ya creados guardan su `deviceModel` en la DB: al aparecer un modelo nuevo no se reasignan solos
    (un device creado con el genérico sigue dibujando el genérico hasta que se le cambie el modelo)

- [ ] **Probar en el navegador los formularios de protocolo y System ID**
  - `DeviceIdentityEditor` (MAVLink F5) solo se verificó contra la API

---

## Flota y lado dron (fuera de este repo)

- [ ] **M300 por OSDK: el nodo WaypointV2 ignora `mode_gimbal` y no manda pitch 0** (`multiUAV_system/onboard_dji`)
  - `dji_waypointV2_node.cpp:768` solo imprime `gimbalPitchMode`: un `mode_gimbal: 1` (interpolar el pitch) que el
    perfil `v2` acepta vuela como FREE sin avisar. En el GCS, `dji_M300` podría ofrecer solo FREE como `psdk`
    (pide un `mission:` propio o separar el perfil, `v2` lo comparten `px4_ros2` y M210)
  - `:282` emite el gimbal solo si el pitch `!= 0`: el pitch es absoluto, 0 = nivelado. Mismo bug que tenía
    `missionEncodePsdk.js` (ya arreglado: se emite cuando cambia, 0 incluido)

- [ ] **Probar el translation node de PX4 con el GCS en SITL**
  - Decisión y uso en `infra/external.md` › Versiones de mensajes de PX4: una sola interfaz `px4_ros2` (`px4_msgs`
    `main`) y el nodo en cada dron con otro PX4. Solo está leído en el código, nunca probado
  - Entorno para el firmware viejo: `px4_ros2_docker` (PX4 1.15.4 + `px4_msgs` `release/1.15`, A PROPÓSITO: es el
    que permite probar versiones viejas). Sin el translation node, el GCS no recibe su telemetría (sus topics no
    llevan `_vN`)
  - Probar: ese PX4 1.15 en SITL con namespace (`/uav_1`) + translation node compilado desde PX4 `main`, contra
    el GCS con `px4_msgs` `main`. Ver que lleguen `status`, `battery`, `local_position` y `vehicle_command_ack`
    (el watchdog de slots marca `missing` si no) y que un comando (Arm) llegue al firmware viejo
  - Si funciona: sumarlo al despliegue del companion de cada dron (al lado del Agent XRCE-DDS)

- [ ] **Completar `infra/external.md` con los repos `MUAV_*` del lado dron**
  - `MUAV_px4_offboard` y `MUAV_psdk_offboard` ya están. Faltan `MUAV_GCS_gz` y `MUAV_psdk_gz` (en
    `px4_ros2_docker`): decir si hacen falta para que un dron (o su simulación) hable con el GCS y sumarlos al
    `.repos` de su distro (`ros2_px4.repos` Jazzy, `ros2_psdk_humble.repos` Humble)

- [ ] **Imagen del ROS bridge: `muavgcs:ros1` vs `muavgcs:noetic`**
  - `compose.ros1.yaml` espera `muavgcs:ros1`; la imagen local es `muavgcs:noetic` (no verificado que tenga
    `/root/catkin_ws` con `aerialcore_gui`). Retaggearla o poner `ROS1_IMAGE` en `infra/local.env`

- [ ] **Construir `infra/docker/ardupilot-sitl`** (reconstruido de las capas de `muav-arducopter-sitl:4.7.2`, nunca
  compilado así) y probar la variante `rover`

- [ ] **Pasar `vtol_1` a `standard_vtol`** (quedó como `x500`) y cambiar el launch del relay del dron a
  `/<device>/slow/<topic completo>`

- [ ] **Habilitar las capacidades opcionales en las unidades que tienen el hardware**
  - `rtk` en los M210/M300 con módulo; `gimbal` / `camera` / `camera_stream` / `lidar_3d` en los x500 que los
    tengan. Sin `camera` un x500 no entra en los tipos de misión de inspección

- [ ] **Verificar los datos físicos de los device models**
  - `config/devices/device_models/_dji_rotorcraft.yaml` (y `dji_M600`): masa, rotores, coeficientes, batería,
    y sensores copiados TAL CUAL del viejo `devices.yaml` (todos 7.2 kg, rotor 0.226 m…). Las velocidades ya no:
    `max` 15 / `navigation` 12 / `mission` 5 son valores de operación elegidos por el equipo (2026-12-21). Los usa el
    modelo de energía de Smart-Flies: un dato falso planifica mal sin avisar. Contrastar con las fichas de DJI
  - Mientras tanto los devices están en modelos genéricos: el planner no gana nada hasta cargar los reales

- [ ] **Verificar la interfaz `sjtu` contra el simulador**
  - sjtu_drone (github.com/NovoG93/sjtu_drone), copia en `/home/grvc/work/sjtu_drone`; arranque
    `tmuxinator start -p /home/grvc/work/sjtu_drone/tmuxinator.yaml` (ROS 2 Iron + rosbridge en el contenedor)
  - Según su README `~/gps/vel` es `TwistStamped` (la interfaz dice `Vector3Stamped`); el estado de vuelo es
    `~/state` (`Int8`) y la interfaz usa `/joint_states`; namespace `/simple_drone` vs `/drone`; messageType sin
    `/msg/`. Expone `~/takeoff`, `~/land`, `~/cmd_vel`, `~/posctrl` y la interfaz no declara ninguno

- [ ] **PX4: publicar la actitud del gimbal**
  - `/fmu/out/gimbal_device_attitude_status` en el `dds_topics.yaml` del dron y `pub/gimbal` en el `mqtt_client`
    (el GCS ya lo suscribe, `px4_ros2.yaml:25-27`). Sin eso, el eje que falta queda desconocido (`null`) y un Gimbal tiene que traer los dos ejes

- [ ] **`mqtt_client` (fork `arpoma16/mqtt_client`, rama `muav/service-bridge`, en `~/ros2_px4_ws/src/work/mqtt_client`)**
  - Hecho en el fork: puente de servicios `bridge.srv` (`56e1e29`) y, en `738cfb9` (commit LOCAL, sin push): `bridge.cmd`
    (`muav/<device>/cmd/<key>` → topic ROS, sobre `{id, ts, ttlMs, message, nan?}`), vencimiento por `ts`/`ttlMs` (los
    servicios responden `expired`) y `nan` como JSON Pointers (`docs/decisions/mqtt.md` › Pieza 2 y 2b). Leído, **no
    compilado ni probado**: compilar y correr `test_cmd_and_envelope.cpp`, y hacer push
  - Revisar en el fork: un sobre sin `ts` nunca vence (`isEnvelopeExpired` da `false`); si `bridge.cmd` despacha en el
    ejecutor ROS o directo desde el hilo de Paho (el orden FIFO del Gimbal CONFIGURE → PITCHYAW depende de ello)
  - Config con las keys snake_case (`srv/command_mission`, `pub/imu`…) y los tipos ROS 1 normalizados a `srv/`; los topics
    de `bridge.srv` y `bridge.cmd` van explícitos (`request_topic`/`response_topic`, `mqtt_topic`), no se derivan
  - Seguridad: ACL en mosquitto (solo el GCS escribe `srv/+/request` y `cmd/+`), relojes sincronizados (NTP/chrony) para
    el descarte por `ts`, LWT. Un request de `command_mission` arma un dron

---

## Pruebas en SITL / hardware

- [ ] **Latencia y escalabilidad en SITL**: nada la mide hoy (`hostPingMonitor` es salud de enlace, no latencia de
  comandos/planificación). Medir con N = 1, 2, 4, 8… UAVs: latencia comando→ack, telemetría→cliente, carga de misión y
  tiempo de planificación; y consumo del server (CPU, eventos WS). Guardar las corridas en un formato comparable
- [ ] **PX4 SITL — gimbal**: yaw absoluto (YAW_LOCK) con `MNT_DO_STAB=0`; signos del cuaternión y qué yaw reporta
  según los flags (`msgDecode.js:231-257`); gimbal manager v2 por MAVLink (nunca volado)
- [ ] **PX4 SITL — pausa/resume** (`pause_resume.mjs px4`; en ArduCopter está verificado)
- [ ] **PX4 SITL — `stay` (hold) en ala fija**
- [ ] **MQTT de punta a punta en SITL**: QoS `best_effort` de `px4_msgs`, respuestas con tipos anidados, misión
  cargada y ejecutada
- [ ] **OSDK (M210/M300) — gimbal absoluto**: pitch -30 dos veces (el segundo no debe mover); yaw de referencia
  heading del dron o norte
- [ ] **`wp_reached` en devices `muav_state_machine` (CATEC/DJI)**: desde que `getByDeviceId` es sincrónico
  completa tareas en todos los protocolos, nunca corrió con ellos: vigilarlo en la próxima misión real
- [ ] **Planner externo de `planning.js` (`/get_plan`)**: en qué referencia de altura manda (sin marca se toma
  relativa)
- [ ] **PSDK (M300) — estado y eventos de la misión WaypointV2 en el GCS** (`server/CLAUDE.md` › Control authority…)
  - Que lleguen `mission_state` / `mission_event` / `control_mode` / `flight_status` / `display_mode` por rosbridge
    (antes del commit `4d41295` de psdk_ros2 los dos de misión dependen de `mission_notifier`)
  - `waypoint_index` del evento 0x10: base 0 supuesta (`wp_reached = index + 1`); si es base 1 la task se completa
    un waypoint antes
  - Un Stop desde el RC o un preempt (setpoint joystick en pausa) cierra la task en ERROR y libera el dron; un
    `waypointV2_stopMission` la deja CANCELLED
  - Si el evento 0x03 también llega con reason 0 en un final normal (hoy se ignora: el fin lo da `mission_notifier`)

---

## BAJO — Vehículos sin unidad que los use todavía

- [ ] **ArduPlane / ArduRover**: sus modos en `vehicleStates.js` (hoy caen en `OTHER`)
- [ ] **VTOL por ROS**: `vtolState` y `vtol_transition` por `px4_ros2` / `px4_mavros` (su encoder descarta la
  acción con un warning; solo MAVLink la manda)
- [ ] **USV / UGV**: `pos[2]` sin sentido, sin takeoff/land, `flightPhase` de superficie
- [ ] **Cooperación UAV↔USV** sobre el DAG de tareas (base móvil, aterrizar sobre un vehículo)
