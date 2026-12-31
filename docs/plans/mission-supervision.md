# Plan: supervisión de misiones, fallos y relevo

**Plan ACTIVO (aprobado 2026-12-31).** Rutas relativas a `multiuav_gcs/`. Ramas: `feat/mission-supervision` (acá y en `mcp_server`) y `feat/monitor-agent` (`gcs_eevee_assistant`).
Objetivo: que un agente vigile la misión como un operador, y que la GCS sepa pausar, reanudar, abortar y completar lo que un robot dejó pendiente.
Principio: autopiloto (failsafe) → reglas de la GCS (~1 s) → agente (casos ambiguos) → operador (aprueba lo riesgoso). El LLM nunca está en el lazo de seguridad.

## Qué falta hoy (leído en el código, sin ejecutar)
- `cancelMission` responde 409 con tareas en vuelo; nadie envía `stopMission` ni `cancelMission` a la máquina de estados.
- Un RTL a mitad de misión puede dejar la tarea abierta: `missionLanding.js` exige haber alcanzado el último waypoint.
- Con `battery_low` se cierra la tarea, pero al dron no se le ordena nada.
- Las anomalías de `missionSignals.js` solo van por WebSocket; el failsafe no genera evento; muchos eventos no llevan `missionId`.
- El `monitor` de eve es un cascarón: 3 tools de lectura, instrucciones de plantilla y nada que lo despierte.

## Fases
1. **Pause, resume y abort**, por robot (`/missions/tasks/:id/...`) y por misión (`/missions/:id/...`).
   - La de misión frena el dispatcher, manda las órdenes en paralelo y confirma por telemetría; muestra el estado por robot si se cumple a medias.
   - Pausar a uno revisa la separación 4D con los demás; reanudar vuelve a chequear batería, enlace y separación; abortar a todos escalona los regresos.
   - Resolver por interfaz: `px4_ros2` no declara pausa ni reanudación de misión; `dji_M300_PSDK` no declara RTL; un ala fija orbita.
2. **Incidentes**: anomalías y failsafe como eventos con `missionId`, solo al cambiar y con filtro de ruido; `GET /events` filtra por misión; la telemetría informa su antigüedad.
3. **Política `on_failure`** por misión, que cada tarea puede pisar: `continue`, `abort_all`, `ask` (`reassign` llega en la fase 5). Un riesgo de seguridad siempre gana.
4. **Saber qué se completó**: `target_id` por waypoint y registro de la captura, no solo de `currentWp`; `parentMissionId` para enlazar el relevo.
5. **Relevo (`reassign`)**: plan nuevo con el resto de la tarea fallida y sus dependientes.
   - Antes de lanzar: confirmar dónde está el robot que falló y validar contra los que siguen volando.
   - Primero cortando la ruta para un robot equivalente; el planner, solo con los objetivos faltantes, como plan B.
6. **Agente `monitor`**: tool `get_mission_status` y las acciones de la fase 1 por MCP, sin `send_command`; un chat por misión que la GCS despierta con cada incidente y un resumen periódico.
   - Empieza en modo sombra: recomienda, no ejecuta, y se compara con lo que decide el operador.
7. **Asistencia ante obstáculos**, solo con el robot ya detenido por su propia evitación y en espera estable.
   - Detectar el bloqueo: evento de evitación (DJI PSDK) o, en los demás, sin avance hacia el waypoint con un obstáculo cerca.
   - Tool `get_obstacle_context`: distancias por lado con su antigüedad, foto de la cámara, resumen del LiDAR 3D si hay, posición, ruta restante y obstáculos del catálogo.
   - Trayectoria: hoy la GCS solo conoce la ruta del plan; ninguna interfaz declara un topic con la que calcula el robot a bordo. Sumar un slot opcional para los que la publiquen.
   - Antes: `obstacle_info` arranca en 100 m por lado, así que "sin dato" parece "libre"; tiene que ser `null`.
   - El agente no pilotea: elige entre maniobras que calcula y valida la GCS (esperar, subir, rodear por un lado, saltar el waypoint, abortar).
   - La GCS limita distancia, velocidad y altura, revisa obstáculos y separación 4D, ejecuta un paso, vuelve a medir y reanuda. Hoy `MoveRelative` no tiene límites.
   - Sin sensor en la dirección del movimiento no se propone esa maniobra. Tope de intentos; después, `on_failure`.
   - La evitación a bordo queda siempre activa y manda sobre la maniobra.

## Pruebas
- Obstáculos en SITL (fase 7): objeto no mapeado en la ruta, sensor mudo, callejón sin salida y obstáculo que se mueve; medir desvíos resueltos y distancia mínima.
- Tests con `DB_STORAGE=:memory:` en cada fase; después, SITL con fallas inyectadas: batería baja, enlace perdido, RTL a mitad de misión, robot caído y orden cumplida a medias.
- Métricas para el Cap. 6: tiempo de recuperación, porcentaje resuelto sin LLM y misión completada frente a replanificar de cero.

## Decisiones
- El agente puede pausar sin aprobación; reanudar, abortar y lanzar un relevo siempre la piden.
- `on_failure` por defecto es `ask`: los demás siguen y, sin respuesta en 120 s (configurable), se aplica `continue`.
- Las maniobras de la fase 7 piden aprobación una por una; esperar no la pide. Según las pruebas, liberar las de bajo riesgo.
- La fase 7 empieza con `px4_ros2` en SITL, que declara distancias, cámara y LiDAR 3D.
- Fuera de alcance: geofences no-fly y desarrollar la evitación reactiva a bordo (la fase 7 usa la que el robot ya tenga).
