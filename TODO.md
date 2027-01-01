# TODO

El ÚNICO backlog de `multiuav_gcs/`. Reglas en `CLAUDE.md` › Docs y backlog. Decisiones: `docs/decisions/`; planes
activos: `docs/plans/`.

**Cada ítem: una o dos líneas.** El porqué y el cómo van en `docs/`, el código o el commit. El detalle que tenían los
ítems de antes está en `git log -p TODO.md`. Rutas relativas a `multiuav_gcs/`.

## ALTO

- [ ] **Medir en simulación (con el operador, no automático) desde dónde mide DJI**: T1 aterriza más alto y T2 pide 30 m (`px4_mavlink` y `px4_ros2` ya medidos: desde cada despegue). `docs/reference/contracts/altitude-reference.md` › Prueba pendiente
- [ ] **El `home` de `px4_ros2` en la GCS es el origen del EKF, y el nodo ya vuelve a su último despegue**: afecta al mapa, a la altura «H», a `flyingRoutes` y al orden de regreso al abortar. Tomarlo del home de PX4. `altitude-reference.md` › Dónde falla
- [ ] **Suposición: el robot despega a la altura del terreno del primer waypoint.** Validador, Mission Elevation, 3D y KML calculan así; el preflight solo AVISA si hay más de 2 m de desnivel. Falta corregir la altura enviada, medir la tolerancia y repetir la comparación antes de cada tarea siguiente (el robot pudo moverse, p. ej. al cambiar batería). `docs/reference/contracts/altitude-reference.md`
- [ ] **Relevo con varias tareas**: cada una vuelve a empezar sobre la base del relevo (`reliefRoute`), aunque la anterior haya aterrizado en otro lado: tramo de más
- [ ] **Batería real**: Smart-Flies no lee `vehicle.battery.flight_time_min` (el x500 se planifica con 2×80 000 mAh); falta además medirlo en vuelo
- [ ] **Smart-Flies sin `ardupilot_mavlink` ni `px4_mavros`**: los planifica como `dji_M300`
- [ ] **LiDAR en x500**: el GCS lo ofrece y `px4_ros2` tiene `compatible_cases: [0, 1]`; habilitarlo o excluirlo
- [ ] **Pushear `mcp_server` y `multiuav_gcs`** y commitear los punteros de submódulos en `llm_planner_gcs`

## Planners

- [ ] **Emitir `tasks[]` en vez de `route[]`** (mip_planner + `MissionSchemaXYZ`): sin eso el flujo automático no tiene dependencias
- [ ] **Página de planning**: elegir el fin de misión (`landing_mode` fijo en 2); preview asíncrono
- [ ] **`builtin`**: volar en SITL una misión que siga el terreno; probar líneas y áreas en el navegador; dibujar el contorno al marcar; rodear por dentro un área cóncava (hoy solo avisa)
- [ ] **Avisos del planner**: un plan cargado desde la vista previa los pierde (solo se ven en pantalla); a ExtApp no se le mandan
- [ ] **Revisar cómo se identifica el objetivo de un waypoint** (sin decidir): conviven y se pisan `target_id` (id del catálogo; `builtin` inventa `g1-p1` si no viene), `target` (NOMBRE, planners de eve; la GCS no lo lee), `tag`, y `type: inspection` / `action.photo` para decir que ahí se inspecciona. Smart-Flies no manda objetivo. Definir una sola forma
- [ ] **Batería desconocida se manda como llena** al planner (`buildPlannerRequest`: `battery_level` por defecto 1, también con lectura 0)
- [ ] **Protocolo `v1` único para planners** (con callback y cancelación): propuesta en `docs/reference/contracts/planner-api.md`, a decidir
- [ ] **`mode_gimbal`**: ofrecer FREE en `mavlink` como en `psdk`; el sandbox de eve lo manda a drones sin gimbal

## Server — Misiones

- [ ] **Supervisión de misiones, fallos y relevo**: plan activo en `docs/plans/mission-supervision.md`
- [ ] **Monitor (fase 6)**: probarlo en vivo (eve + MCP + SITL), aviso en la UI de una aprobación suya, comparar `agent_assessment` con `mission_order`
- [ ] **Obstáculos, probar en SITL** (`px4_ros2`): si `DO_REPOSITION` saca al nodo offboard, si éste retoma solo, y si su evitación sigue actuando
- [ ] **Obstáculos, falta**: saltar waypoint (ninguna interfaz tiene el comando)
- [ ] **ExtApp (acordar)**: lat/lon cruzadas en `/drones/mission/start`; no se le avisa de error, rechazo ni vencimiento; sin reintento; `all ok` a lo rechazado; un `id` no numérico nunca recibe avisos. API propuesta: `docs/reference/contracts/external-app-api.md`
- [ ] **La API no tiene autenticación**: quien llega al puerto puede pedir misiones y comandar robots. Separar lo de la app externa
- [ ] **Schedules**: volar `autoLaunch`, replan y aprobación; `far` no se puede saltar; un plan lanzado a mano sale `manual`
- [ ] **Velocidad por waypoint en el M300**: medir qué tramo controla y confirmar `use_local_cruise_vel`
- [ ] **`wp_acceptance_radius`** en los modelos de ala fija / VTOL
- [ ] **Separación y terreno con datos reales**: falsos positivos, `INSPECTION_DWELL`, opentopodata con y sin internet
- [ ] **Separación en `POST /missions/validate`** (XYZ, LLM): sigue suponiendo la misma cota de despegue; la carga ya la compara bien
- [ ] **DEM local** (offline, más resolución que 25 m) compartido entre validador y 3D; chequear el ascenso de despegue
- [ ] **Colisiones respetando el grafo de tareas**: comparar tramos paralelos en todo su largo; reservas 4D con esperas
- [ ] **Gate de energía**: `min_takeoff_battery` por modelo y override en el flujo automático; `low_battery` por modelo
- [ ] **UAV caído o sin batería**: avisar al LLM; el dron que vuela sigue su ruta tras `battery_low` (no se le ordena nada)
- [ ] **Relevo, plan B**: pedir al planner solo los objetivos que faltan (`requestPlanning` + `target_id`, enlazado al padre)
- [ ] **Replanificación determinista** en el server, expuesta al LLM por MCP (achica `planner.md`)
- [ ] **Leer parámetros por MAVLink** para verificar el device model

## Viento y meteorología

Hoy no se tiene en cuenta en ningún lado: `meteo` existe en el pedido al planner pero va siempre vacío
(`controllers/mission.js`, `req.body.meteo` comentado). En orden de dependencia; antes de empezar, plan en `docs/plans/`.

- [ ] **1. Límites por modelo**: `limits.max_wind` y `max_gust` (m/s), lluvia y rango de temperatura en el device model, con la fuente del dato (manual del fabricante). Sin dato declarado: aviso, nunca "apto"
- [ ] **2. De dónde sale el dato**: proveedor intercambiable como el de terreno (`models/weather/`): `none`, `manual` (el operador lo carga) y pronóstico por internet (candidato: Open-Meteo, a verificar). Manda la ubicación de la misión afuera: que se pueda apagar
- [ ] **3. Formato de `meteo`**: definir uno solo (hoy `z.any()`): viento y ráfaga en m/s, dirección DESDE la que sopla en grados, altura de la medida, lluvia, visibilidad, temperatura, fuente y hora. Un dato viejo cuenta como "sin dato"
- [ ] **4. Viento a la altura de vuelo**: el pronóstico suele darse a 10 m y arriba sopla más; pedirlo a varias alturas o extrapolar, y validar con la más alta de la ruta
- [ ] **5. Viento medido por el dron**: slot de telemetría `wind`: `WIND_COV` (PX4) y `WIND` (ArduPilot) por MAVLink; verificar si `px4_ros2` y DJI lo publican. Es el mejor dato en vuelo, y sirve al resto de la flota cercana
- [ ] **6. Chequeo antes de despegar** (`preflight.js`): error si viento o ráfaga pasan el límite del modelo, aviso cerca del límite o sin dato. Se repite al despachar cada tarea, al lanzar un relevo y en los schedules (`wait_for` de viento, ventana de buen tiempo)
- [ ] **7. Energía** (`flightBudget.js` + `lib/energy.py`, que tienen que seguir iguales; hoy no cuentan viento). Multirrotor: mantiene la velocidad sobre el suelo y gasta más. Ala fija: mantiene la del aire y tarda más de cara al viento. La vuelta a casa se calcula con el viento en contra
- [ ] **8. Planners**: pasarles `meteo`; costo del arco según el rumbo (ida ≠ vuelta, la matriz deja de ser simétrica), salir contra el viento y volver a favor. Con el viento también cambian los tiempos, y con ellos las reservas 4D
- [ ] **9. Inspección**: más distancia a la estructura con ráfagas y del lado desde el que el viento empuja hacia ella; turbulencia detrás de torres y aerogeneradores; exigir rotor parado y conocer su orientación; fotos movidas
- [ ] **10. En vuelo**: incidentes `WIND_HIGH` y `WIND_GUST` para el monitor, que recomienda pausar o volver; revisar la batería contra el viento real. Ojo: con viento fuerte, quedar en espera también gasta. El corte duro es regla de la GCS, no del LLM
- [ ] **11. UI**: viento (flecha, velocidad, ráfaga, hora y fuente) en el mapa y al lanzar, con el límite de cada dron; carga manual; guardar con la misión las condiciones con las que voló
- [ ] **12. Marinos (USV, UUV)**: oleaje y corriente, con límites propios
- [ ] **13. Probar en SITL**: viento y ráfagas en Gazebo; comparar energía y tiempo estimados contra los volados, y ajustar el modelo con vuelos reales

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

- [ ] **UI de supervisión**: probar con SITL (en el navegador solo se probó con drones simulados)
- [ ] **Abort de una tarea cerrada**: el server no expone `isHolding` ni las misiones cerradas con drones en el aire; tras recargar no hay botón
- [ ] **Eventos sin tarea**: `Event` no guarda `taskId`; el reporte de misión los reparte por hora y uno del borde puede caer en otra tarea
- [ ] **Device**: toast de ACK con Gimbal; probar GPS, actitud (signos en DJI) y RADIO_STATUS con equipo real
- [ ] **Mapa y 3D**: relieve en 2D, batimetría, marcador de waypoint de inspección, icono `rover`, GLB para los genéricos
- [ ] **`markersbase` → `bases`** (contrato WS y YAML, en un commit)
- [ ] **Reasignar `deviceModel`** al subir un modelo nuevo

## Flota y lado dron

- [ ] **Telemetría mínima por tipo de robot**: propuesta en `docs/reference/contracts/robot-telemetry.md`, a decidir. Primero: fase de vuelo y estado VTOL en `px4_ros2`; batería y estado en USV/UGV; referencia de la altura
- [ ] **M300 OSDK**: el nodo WaypointV2 ignora `mode_gimbal` y no manda pitch 0
- [ ] **Translation node de PX4** en SITL con PX4 1.15 (`infra/external.md`)
- [ ] **Infra**: repos `MUAV_*` en `external.md`, imagen `muavgcs:ros1` vs `noetic`, compilar `ardupilot-sitl`
- [ ] **Configurar unidades**: `vtol_1` → `standard_vtol`, capacidades opcionales (`gimbal`, `camera`, `rtk`, `lidar_3d`)
- [ ] **Verificar los datos físicos** de los device models DJI (hoy copiados, iguales para todos)
- [ ] **Interfaz `sjtu`** contra el simulador
- [ ] **Aerostack2, suelo con desnivel**: su despegue corregido (`takeoff_plugin_position`) voló 9 m más arriba que el origen; falta más abajo, y proponer el arreglo a Aerostack2
- [ ] **Aerostack2, altura elipsoidal**: sin convertir a AMSL (geoide, o que la publique la plataforma); la vista 3D con terreno y sin home dibuja mal la altura
- [ ] **Aerostack2, reinicio de la GCS en vuelo**: se pierde el id del plan y no se puede pausar, detener ni volver a casa; solo aterrizar
- [ ] **Aerostack2, plan fallido**: la GCS manda STOP si un paso falla en vuelo; solo probado con tests, no en simulación
- [ ] **PX4: publicar la actitud del gimbal** (uXRCE-DDS y `mqtt_client`)
- [ ] **`mqtt_client`: publicar los slots `gps` y `attitude`**: sin ellos el detalle de un PX4 por MQTT los muestra vacíos

## Pruebas en SITL / hardware

- [ ] PX4: gimbal (yaw, cuaternión, manager v2), pausa/resume, `stay` en ala fija; MQTT de punta a punta
- [ ] **Aerostack2 en simulación, con el operador**: el giro si la misión pide otro yaw (sin límite de velocidad). Ya volaron la misión completa, pausar, reanudar, detener, volver a casa y abortar
- [ ] **Aerostack2, recuperar el control en el aire**: con PX4 en otro modo (RTL) pisaba sus consignas, y al volver a Offboard el dron cayó. Corregido en `as2_platform_pixhawk`; falta volarlo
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
