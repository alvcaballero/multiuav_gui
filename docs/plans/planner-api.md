# API de planificadores

Estado: propuesta, sin implementar. Al cerrarla pasa a `docs/decisions/planner-api.md` y sus pendientes a `TODO.md`.

## Por qué

Hoy el GCS habla con UN planificador, Smart-Flies, cableado: `PLANNING_HOST` (una URL), endpoints fijos
(`/mission_request` + `/get_plan`, `models/planning.js`), polling de 10 s con timeout de 120 s y la respuesta con la
forma de Smart-Flies (`route[]` + `attributes`). Consecuencias:

- No se puede tener más de un planificador ni elegir cuál planea una misión.
- Smart-Flies emite las mismas claves para todos los drones y el validador rechaza las que el perfil de la interfaz
  no admite (`TODO.md`: "Smart-Flies emite las mismas claves para todos los drones").
- El filtro de qué drones pueden volar una misión vive en el TIPO de misión (`planning/config.yaml` ›
  `vehicleTypes`/`capabilities`). Pero lo que realmente varía es qué sabe volar cada planificador.
- Código muerto: el flag `planningServer` (nadie lo lee), `planningModel.localPlanning()` y el branch `isPlanning`
  de `requestMission`.

## Decisiones tomadas

1. **Compatibilidad por tipo de aeronave y capacidades**, las mismas dos dimensiones que ya usa el tipo de misión
   (`vehicleTypes` + `capabilities`, catálogo de `docs/decisions/vehicle-platforms.md`). Nada de listas de
   categorías.
2. **Registro por archivo de configuración**, con N planificadores. Al arrancar el server comprueba cada uno y
   habilita solo los que responden.
3. **Hay un planificador interno sencillo, integrado en el GCS** (`builtin`, vecino más cercano). Es el fallback para
   poder planear cuando no hay ningún planner registrado y habilitado. Habla el mismo contrato que los demás
   (manifiesto, `submit`, `poll`), pero en proceso. Su costo es O(objetivos × drones), milisegundos, acotado por
   `limits.maxTargets`; si algún día se le agrega algo más pesado (2-opt, etc.) se mueve a un `worker_thread`, sin
   sacarlo del GCS.
4. **Smart-Flies se registra sin cambios de protocolo** (adaptador); solo cambia lo que emite por dron.
5. **Un planner pedido explícitamente y caído NO cae al `builtin`**: la misión falla con error claro. Cambiar de
   planner cambia la calidad del plan; no se hace en silencio.
6. **El planner solo recibe la foto del request** (no consulta al GCS mientras calcula): reproducible.
7. **El registro reserva `headers:`** por planner (token, etc.), sin uso por ahora.

## Modelo

```
tipo de misión (qué pide)  ──┐
                             ├─► dispositivos candidatos = online ∩ libres ∩ cumplen AMBOS
planner (qué soporta)  ──────┘
```

Un dron es candidato si cumple el requisito del tipo de misión Y el que el planner declara para ese tipo de misión.
La misma función `requirementMismatch` (`planningRequirements.js`) sirve para los dos; se aplica dos veces.

## 1. Registro: `server/config/planning/planners.yaml`

```yaml
planners:
  - id: smart-flies
    label: Smart-Flies (MILP, inspección de torres)
    url: http://localhost:8004
    protocol: smart-flies      # adaptador legacy: /mission_request + /get_plan
    manifest:                  # el legacy no sabe describirse: se declara aquí
      cases:                   # lo que ya declara su devices.yaml (compatible_cases)
        - { case: 0 }
        - { case: 1 }
        - { case: 2 }
      requirements:
        vehicleTypes: [multirotor]
        capabilities: [autonomous_mission, camera, gimbal]
  - id: simple
    label: Planificador simple
    url: http://localhost:8010
    protocol: v1               # el protocolo de este documento
    default: true              # el que se usa si la solicitud no pide uno
```

- `protocol: v1` → el manifiesto se pide al planner (`GET /v1/manifest`); un `manifest:` en el YAML se ignora.
- `protocol: smart-flies` → adaptador del GCS; el manifiesto sale del YAML.
- `headers:` (opcional, por planner): cabeceras que el GCS manda en cada llamada. Reservado.
- `builtin` NO va en el archivo: siempre existe, siempre está habilitado.
- **Elección** (`plannerSelection.js`): el `planner` de la solicitud si lo trae (si no existe, no soporta el tipo de
  misión o está deshabilitado → error); si no, el `default: true`; si no, el primero registrado y habilitado; si no
  hay ninguno, `builtin`. Solo un `default: true`.
- `PLANNING_HOST` / `PLANNING_SERVER` se eliminan. Variable nueva opcional: `PLANNERS_FILE`.

### Comprobación al arrancar

Por cada planner: `GET {url}/v1/health` (o el equivalente del adaptador) con timeout de 3 s, y para `v1`
`GET /v1/manifest`, validado con zod. Resultado por planner: `enabled` | `disabled` + motivo (`unreachable`,
`invalid manifest`, `protocol version`). Se loguea una línea por planner. Un planner deshabilitado NO tumba el
server. Se reintenta en segundo plano cada 30 s, así un planner que arranca después se habilita solo.
Si ninguno está habilitado, `POST /missions/requests` falla con error claro, no se queda esperando.

## 2. Protocolo `v1` (HTTP + JSON)

Asíncrono: planear tarda segundos o minutos. Dos formas de saber que terminó: polling (por defecto) o callback.

### `GET /v1/health`
`200 { "status": "ok" }`. Nada más; sirve para el chequeo de arranque y para el reintento.

### `GET /v1/manifest`
```json
{
  "protocol": "v1",
  "name": "simple",
  "version": "0.1.0",
  "cases": [
    { "case": 1, "targetTypes": ["point"], "capabilities": ["camera"] },
    { "case": 4, "targetTypes": ["any"] }
  ],
  "requirements": {
    "vehicleTypes": ["multirotor", "vtol"],
    "capabilities": ["autonomous_mission"]
  },
  "output": "tasks",
  "limits": { "maxDevices": 20, "maxTargets": 200 },
  "callback": true
}
```
- `cases`: lo que sabe planear, por `case` (el contrato semántico con el planner, el mismo que usa Smart-Flies; el
  `id` de `planning/config.yaml` es del GCS y un planner externo no lo conoce). Cada entrada puede traer:
  - `targetTypes`: la forma de los objetivos que acepta para ese `case` (el `type` del tipo de misión: `point`,
    `object`, `path-object`…; `any` = todos). Hace falta porque un mismo `case` puede cubrir tipos de misión con
    objetivos distintos (el `case: 1` es "torre", `object`, y "vegetación", `point`).
  - `capabilities` / `vehicleTypes`: estrechan `requirements` solo para ese `case` (se suman, no reemplazan).
- Un tipo de misión es planeable por un planner si su `case` está en `cases` y su `type` en `targetTypes` (o falta
  `targetTypes`). Si ningún planner habilitado lo planea, la solicitud falla con `422`.
- `requirements`: lo que TODO dron debe cumplir para este planner.
- `output`: `tasks` (grafo con `depends_on`) o `route` (legacy, el GCS lo convierte en tareas sin dependencias).
- `callback`: si acepta `callbackUrl` en vez de polling.

### `POST /v1/plans` → `202`
Request:
```json
{
  "id": "42",
  "callbackUrl": "http://gcs:4000/api/planners/callback/42",
  "missionType": { "id": 0, "case": 0, "name": "Inspeccion de linea" },
  "locations": { },
  "meteo": { },
  "settings": { "inspection_speed": 7, "navigation_speed": 15 },
  "devices": [
    {
      "id": "uav_1",
      "base": { "id": 3, "latitude": 37.13, "longitude": -6.47 },
      "batteryLevel": 0.92,
      "vehicle": {
        "deviceModel": "dji_M300", "vehicleType": "multirotor",
        "capabilities": ["autonomous_mission", "camera", "gimbal"],
        "physics": { }, "battery": { }, "speeds": { }
      },
      "missionProfile": {
        "params":  { "idle_vel": { "type": "number", "min": 0 } },
        "actions": { "gimbal": { }, "yaw": { } },
        "waypointParams": { "speed": { } }
      }
    }
  ]
}
```
- `id`: la PK interna de la misión (como hoy). Es la clave de idempotencia: repetir el POST con el mismo `id` no
  duplica el trabajo.
- `devices[].vehicle`: lo que ya manda `planningProfileOf` (sin `obstacle_sensor`).
- `devices[].missionProfile`: **lo nuevo**. El perfil efectivo del dron (`categoryModel.missionProfile(category,
  missionRestrictionOf(device))`): claves de `params`, `actions` y `waypointParams` que su interfaz y su modelo
  admiten. **Contrato: el plan solo puede usar claves de ese perfil.** Cierra el TODO de las claves.
- `category` sigue yendo mientras exista un planner que lo lea (Smart-Flies).
- Coordenadas: geodésicas, como hoy. Un planner que trabaje en ENU convierte por su cuenta.

Response `202`: `{ "id": "42", "status": "queued" }`. Errores síncronos (`400` request inválido, `409` ocupado,
`422` no soporta algo declarado en el manifiesto): cuerpo `{ "error": { "code", "message" } }`.

### `GET /v1/plans/{id}`
```json
{ "id": "42", "status": "queued|running|done|failed|cancelled",
  "progress": 0.4, "warnings": ["..."], "plan": { }, "error": { "code": "INFEASIBLE", "message": "..." } }
```
- `plan` solo con `done`; `error` solo con `failed`.
- `warnings` viajan siempre (modelo desconocido planeado con el default, etc.) y el GCS los muestra.
- Códigos de `error`: `INFEASIBLE`, `NO_DEVICES`, `INVALID_REQUEST`, `INTERNAL`.

### `DELETE /v1/plans/{id}`
Cancela. `204`; idempotente. El GCS lo llama al cancelar la misión mientras está en `PLANNING`.

### Callback (opcional)
Si el manifiesto dice `callback: true` y el request trae `callbackUrl`, el planner hace `POST` con el mismo cuerpo
que `GET /v1/plans/{id}` al terminar. El polling sigue siendo la red de seguridad: el GCS pregunta igual cada 30 s.

### El `plan`
El formato de misión del GCS (`tasks[]`, ver `server/CLAUDE.md` › Mission Planning System):
```json
{ "tasks": [
    { "task_id": "t1", "device": "uav_1", "action": "TAKEOFF", "depends_on": [], "params": {}, "wp": [] },
    { "task_id": "t2", "device": "uav_1", "action": "ROUTE",   "depends_on": ["t1"], "params": {}, "wp": [] }
] }
```
`route[]` sigue aceptado si `output: route`. `initMission` no cambia: normaliza y valida con
`assertMissionValid`. El validador sigue estricto (no se sanea nada en el GCS: lo que el planner emita fuera del
perfil, falla la misión con el motivo).

## 3. Lado GCS

Módulo nuevo `server/models/planners/`:

| Archivo | Responsabilidad |
| ------- | --------------- |
| `plannersRegistry.js` | Lee `planners.yaml`, valida con zod, chequea al arrancar, reintenta, expone `get(id)` / `list()` / `default()` |
| `plannerClient.js` | Cliente del protocolo `v1` (`submit`, `poll`, `cancel`, `manifest`) |
| `adapters/smartFlies.js` | Traduce `v1` ↔ `/mission_request` + `/get_plan`; convierte la respuesta a `route[]` |
| `builtin/nearestNeighbor.js` | El planificador interno (sección 4); puro, sin I/O, se prueba con datos |
| `plannerSelection.js` | Elige planner: el pedido en la solicitud, si no el `default`; comprueba que soporte el `missionType` |

- `planning.js` pierde `PlanningRequest`/`fetchPlanning`/`localPlanning`; el polling pasa al cliente.
- `decodeMissionRequest` recibe el planner: filtra con `requirementMismatch` dos veces (tipo de misión y planner) y
  agrega `missionProfile` por dron.
- `POST /missions/requests` acepta `planner` opcional (id). `GET /planners` lista id, label, estado y manifiesto,
  para que el cliente ofrezca elegir.
- La misión guarda con qué planner se planeó (`Mission.request.planner`), igual que debería guardar el prompt del
  agente LLM (`TODO.md`).
- Errores a la misión (`errorMessage`): planner no disponible, no soporta el tipo, `INFEASIBLE`, timeout. Timeout
  por planner (`timeoutS` en el YAML, 120 por defecto).

## 4. Planificador interno (`builtin`, vecino más cercano)

Vive en el GCS (`server/models/planners/builtin/nearestNeighbor.js`) y es el fallback cuando no hay planner
registrado y habilitado. Es una función pura: `plan(request) → { tasks, warnings }`; el cliente la envuelve con
`submit`/`poll` para que el resto del GCS no sepa si el planner es interno o HTTP.

**Manifiesto** (fijo en código): `vehicleTypes: [multirotor, vtol]`, `capabilities: [autonomous_mission]`
`output: tasks`, `limits.maxTargets` (500; por encima, `422`, no se cuelga el server). `cases`:
`{case: 1, targetTypes: [point], capabilities: [camera]}` (vegetación) y `{case: 4, targetTypes: [any]}` (sobrevuelo).

**Algoritmo** (voraz, sin solver):
1. Cada dron parte de su base, con distancia acumulada 0.
2. Mientras queden objetivos: se elige el dron con MENOR distancia acumulada (balancea carga) y toma el objetivo no
   visitado más cercano a su posición actual; ese objetivo pasa a ser su posición y suma la distancia.
3. Al terminar, cada dron con objetivos emite `TAKEOFF → ROUTE(objetivos en ese orden) → RTL/LAND`, encadenado con
   `depends_on`. Un dron sin objetivos no emite tareas.
4. Distancias en metros sobre una proyección local de las coordenadas del request (los objetivos son locales, no
   hace falta geodesia exacta). Velocidades de `vehicle.speeds` / `settings` solo para estimar tiempo.
5. Emite solo claves de `missionProfile` del dron (si el perfil no admite `speed` por waypoint, no lo escribe).
6. Avisos en `warnings`, no errores: ruta estimada más larga que la autonomía (`battery`/`batteryLevel`), dron
   descartado por falta de base, etc.

**Qué NO hace**: evitar colisiones entre drones ni con obstáculos, optimizar el orden (sin 2-opt), ni optimizar
energía. Para eso están los planners registrados (Smart-Flies, `mip_planner`). 2-opt por dron es la primera mejora
barata si el vecino más cercano se queda corto.

**Tipos de misión** (los dos son de objetivos reducibles a una lista de puntos):
- **Vegetación** (id 3, `case: 1`, `type: point`): visita cada punto y usa la cámara.
- **Sobrevuelo** (tipo NUEVO, `case: 4`, `targetTypes: [any]`): pasa por encima de los objetivos, de cualquier
  forma. Un objeto es un waypoint sobre su posición; un `path-object` son sus vértices en orden, que el vecino más
  cercano trata como un solo bloque (entra por el extremo más cercano y sale por el otro; no lo parte). Sin cámara,
  a la altura segura del `settings`. Hay que agregarlo a `planning/config.yaml` (`vehicleTypes: [multirotor, vtol]`,
  `capabilities: [autonomous_mission]`).

El resto (torre, línea, lidar) queda para los planners registrados; sin ninguno, la solicitud falla con `422`.

## 5. Smart-Flies

- Se registra con `protocol: smart-flies` y manifiesto declarado en el YAML.
- Cambio en Smart-Flies (`modules/yaml.py:print_Route`): escribir solo las claves de `missionProfile` del dron
  (`mode_yaw`, `mode_landing`, `mode_gimbal`, `idle_vel`, `max_vel`, `speed`). El adaptador reenvía `missionProfile`
  dentro de cada device del request legacy.
- Más adelante, si se quiere, Smart-Flies expone `v1` nativo y se pasa a `protocol: v1`.

## Fases

1. **HECHA** — `planners.yaml` + registry + chequeo al arrancar + adaptador Smart-Flies, y borrados `planningServer`,
   `localPlanning`, `isPlanning`. Detalle: `server/CLAUDE.md` › Mission planners. Solo `protocol: smart-flies`; el
   `v1` entra con el primer planner que lo hable. Dos diferencias con lo que había: un plan fallido de Smart-Flies
   (`Planner failed: …`) falla la misión al instante en vez de esperar el timeout, y `PLANNING_HOST` /
   `PLANNING_SERVER` ya no se leen.
2. **HECHA** — filtro doble (tipo de misión ∩ manifiesto del planner) y `missionProfile` por dron en el request;
   Smart-Flies escribe solo esas claves. Detalle: `server/CLAUDE.md` › Mission planners. Lo que cambió respecto a
   lo escrito arriba:
   - El manifiesto se valida al arrancar (`manifestProblems`): un nombre que no existe deshabilita el planner con el
     motivo, y un `case` solo puede ESTRECHAR los `vehicleTypes` del planner.
   - `select()` recibe el tipo de misión: `UNSUPPORTED` si ningún planner habilitado lo planea.
   - **Hallazgo**: arreglar las claves no bastaba. Smart-Flies manda siempre `mode_yaw: 2` (RC) y `px4_mavlink` /
     `ardupilot_mavlink` solo ofrecen `[0, 3]`. `UAV.fit_Option` reemplaza un valor de select que el perfil no
     ofrece por el default del perfil y lo avisa en `warnings`. Los números nunca se tocan.
   - El manifiesto de Smart-Flies declara `targetTypes` por `case` (el `case: 1` es torre, `object`, y vegetación,
     `point`: esta última no es de Smart-Flies). Exige `camera` y `gimbal`, solo multirotor: un VTOL no entra
     (decisión de la sección «Decisiones» pendiente: se edita en `planners.yaml`).
3. **HECHA** — `GET /api/planners` (estado + manifiesto, nunca `headers`), campo opcional `planner` en
   `POST /api/missions/requests` y el id del planner guardado en `Mission.request.planner` (no se le manda al
   planner). Un rechazo que el cliente puede corregir sale como error HTTP con `code`: 400 `INVALID_PLANNER` (no es
   un string), 400 `UNKNOWN_MISSION_TYPE` / `UNKNOWN`, 422 `UNSUPPORTED` (ese planner, o ninguno, no planea ese
   tipo), 503 `DISABLED` / `NO_PLANNER` (caído). Además queda la misión `cancelled` con el motivo. Los rechazos
   de siempre (sin dispositivos, request inválido) siguen respondiendo 200, como antes: no los toqué.
4. **HECHA** — planificador interno `builtin` (vecino más cercano): `models/planners/builtin/nearestNeighbor.js`
   (puro) + `adapters/builtin.js`, registrado en `planners.yaml` (`protocol: builtin`, sin `url` ni `manifest`: el
   manifiesto es `BUILTIN_MANIFEST`, fijo en código). Tests: `test/test-builtin-planner.js`. Con él, vegetación y
   sobrevuelo se planean sin ningún planner externo. Lo que difiere de la sección 4:
   - **Una tarea por dron**, no `TAKEOFF → ROUTE → RTL` encadenadas: el primer `wp` es el `takeoff`, sube a la
     altura de trabajo sobre la base y el fin lo da `params.mode_landing` (`settings.landing_mode`). Sin
     `depends_on`: encadenar tres tareas del mismo dron solo agregaba tres cargas al dispositivo.
   - Salida en geodésicas `[lat, lon, alt]` relativa al despegue (`altitude_ref` ausente), como Smart-Flies; la
     distancia se calcula en un plano tangente solo para ordenar.
   - Cada grupo de `locations` es un bloque (los vértices de un `path-object` van en orden, entrando por el
     extremo más cercano). Vegetación vuela a `vertical_offset` y mira abajo con `photo`/`gimbal` si el perfil los
     tiene; sobrevuelo a `security_height`, sin cámara.
   - Respeta el contrato del perfil: solo claves del `missionProfile`, un valor de select no ofrecido pasa a su
     default y un número se acota a su rango (cada cambio, un aviso). Sin perfil: ni `params` ni acciones.
   - **El tipo de misión «sobrevuelo»** es el id 4 de `config.yaml` (`case: 4`, `type: object`, multirotor/vtol +
     `autonomous_mission`). `type: object` porque el mapa elige un punto por objetivo, que es lo que toma; su
     `targetTypes: [any]` en el manifiesto queda listo para otros tipos, pero hoy un sobrevuelo no se arma con
     `path-object` desde el mapa.
   - Sin avisos de batería/autonomía (la sección 4 los mencionaba): el perfil físico no trae una autonomía que
     dé una estimación honesta. Va a `TODO.md`.
   - `planRunner` hace un primer `poll` inmediato: sin eso un plan ya hecho esperaba el periodo de 10 s.
   - Vegetación (id 3) vuelve a tener quién la planee: Smart-Flies solo toma `object`, así que va al `builtin`.
5. Callback y cancelación (`DELETE`), si el polling se queda corto.

## Sin decidir

- (Resuelto en la fase 4) `type` son `path-object`, `object`, `point`; `locations` es una lista de grupos
  `{name, items:[{latitude, longitude}]}`: un grupo con los vértices en orden en `path-object`, uno por punto en
  `object` y `point` (`client/src/common/util/planningService.js`). `targetTypes` usa esos valores.
- Si un planner externo puede registrar tipos de misión propios (con `settings`) en el catálogo: fase posterior.
- Si `builtin` debe respetar `base` por dron como punto de partida Y de regreso, o puede regresar a otra base
  (hoy `assignments` liga dron y base; se asume la misma).
