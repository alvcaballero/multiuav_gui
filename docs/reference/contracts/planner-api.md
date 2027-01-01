# API de planificadores

Reglas comunes en [README.md](README.md). Por qué se hizo así lo actual: `docs/decisions/planner-api.md`.

Un planificador recibe un pedido (qué inspeccionar, con qué robots) y devuelve un plan (quién va a dónde y en qué
orden). **No habla con los robots, no lanza nada y no consulta a la GCS mientras calcula**: todo lo que necesita está en
el pedido, y el mismo pedido se puede repetir.

---

# Hoy

## Cuatro formas distintas de conectarse

| Planificador | Cómo se conecta | Forma del pedido | Salida |
| --- | --- | --- | --- |
| Smart-Flies | Registro `planners.yaml`, protocolo `smart-flies` | Geodésica | `route[]` |
| `builtin` | Mismo registro, dentro de la GCS | La misma | `tasks[]` |
| `mip_planner` | Fuera del registro: `/plan`, `/plan/async`, `/plan/status/{id}` | Local ENU, otros nombres | `route[]` en XYZ |
| Agentes de eve | Fuera del registro, por herramientas MCP | La que arma el agente | Misión en XYZ |

Quien quiera sumar un planificador tiene que imitar a Smart-Flies o escribir un adaptador en
`server/models/planners/adapters/`.

## Lo que ya está bien y se conserva

- **Registro con varios planificadores** (`server/config/planning/planners.yaml`), consultados al arrancar y cada 30 s
  si están caídos. `GET /api/planners` los lista.
- **Manifiesto**: qué casos planea y qué exige de cada robot (tipo de vehículo y capacidades).
- **Doble filtro**: un robot llega al planificador solo si sirve para el tipo de misión y para ese planificador.
- **`missionProfile` por robot**: qué parámetros y acciones admite. Un plan que use otra cosa se rechaza.
- **Adaptador con tres llamadas**: `check()`, `submit(pedido)`, `poll(id)`.

## El protocolo `smart-flies`

| Llamada | Qué hace |
| --- | --- |
| `GET /status` | Está vivo |
| `POST /mission_request` | Acepta el pedido, puede devolver `warnings` |
| `GET /get_plan?IDs=<id>` | `results[id].route` cuando está; un texto `Planner failed: …` si falló |

Los `warnings` son textos y también pueden venir con el plan (`results[id].warnings`). La GCS los junta sin repetir, los guarda con el plan y se los muestra al operador (evento, Schedules, reportes de
planes y de misión); no frenan el despegue.

La GCS pregunta cada 10 s hasta `timeoutS` (120 por defecto). Lo que envía (`buildPlannerRequest`):

```json
{
  "id": 1798711200000,
  "name": "automatic",
  "case": 1,
  "targetType": "object",
  "meteo": [],
  "locations": [{ "name": "Linea 1", "items": [{ "latitude": 37.19, "longitude": -6.70 }] }],
  "devices": [{
    "id": "uav_1",
    "category": "px4_ros2",
    "vehicle": { "…": "tipo, capacidades, batería, velocidades y límites del modelo" },
    "missionProfile": { "params": {}, "actions": {}, "waypointParams": {} },
    "settings": { "base": [37.19, -6.70, 3], "battery_level": 0.8, "landing_mode": 2, "inspection_speed": 7 },
    "start": { "latitude": 37.1901, "longitude": -6.7001 }
  }]
}
```

`start` es dónde está el robot ahora. Falta si no se conoce, si está lejos de su base (más de `PREFLIGHT_MAX_DISTANCE_M`) o
si la misión tiene fecha: entonces sale de la base.

## Problemas de lo actual

1. **Sin lectura de batería, el planificador cree que está llena.** `battery_level` arranca en 1 (el valor por defecto
   del tipo de misión) y solo se reemplaza si hay lectura. También pasa con una lectura de 0.
2. **Configuración y estado van juntos en `settings`**: base, batería, velocidades y forma de aterrizar.
3. **Solo el `builtin` usa `start`.** Smart-Flies lo ignora y supone que el robot sale de su base.
4. **No se mandan obstáculos, zonas prohibidas ni las otras misiones en vuelo.** El `mip_planner` sí tiene
   `collision_objects`, pero por su propia vía.
5. **`meteo` va siempre vacío.**
6. **No está claro qué objetivo cubre cada waypoint**: conviven `target_id`, `target`, `target_name`, `tag` y el tipo del
   waypoint. Smart-Flies no manda ninguno, y sin eso no se sabe qué quedó sin inspeccionar.
7. **No se puede cancelar**: la GCS deja de preguntar y el planificador sigue calculando.
8. **El fallo es un texto.** No se distingue «imposible» de «mal pedido» o «se rompió».
9. **Dos marcos de coordenadas**, según qué planificador sea.

---

# Ideal: protocolo `v1`

Parte del `v1` diseñado en `docs/decisions/planner-api.md` y le suma lo que falta. HTTP + JSON, asíncrono.

| Llamada | Respuesta | Uso |
| --- | --- | --- |
| `GET /v1/health` | `200 { "status": "ok" }` | Arranque y reintentos |
| `GET /v1/manifest` | Qué sabe planear | Filtrar tipos de misión y robots |
| `POST /v1/plans` | `202 { "id", "status": "queued" }` | Pedir un plan |
| `GET /v1/plans/{id}` | Estado, avance, plan o error | Consultar |
| `DELETE /v1/plans/{id}` | `204`, aunque ya no exista | Cancelar |

Repetir `POST` con el mismo `id` y el mismo contenido devuelve el trabajo existente. Con otro contenido, `409`.

## Manifiesto

```json
{
  "protocol": "v1",
  "name": "smart-flies",
  "version": "2.1.0",
  "missionTypes": [{ "case": "tower_inspection", "targetTypes": ["point"], "vehicleTypes": ["multirotor"] }],
  "requirements": { "vehicleTypes": ["multirotor"], "capabilities": ["autonomous_mission", "camera"] },
  "frame": "geodetic",
  "features": {
    "dependencies": true, "obstacles": true, "separation": true,
    "wind": false, "partialReplan": true, "callback": false
  },
  "limits": { "maxDevices": 10, "maxTargets": 500, "maxTimeS": 600 }
}
```

- **`features` es obligatorio y honesto.** Si el pedido trae obstáculos y el planificador no los usa, la GCS se lo
  avisa al operador. No usarlos y callarse es lo peligroso.
- **`frame`**: el planificador elige `geodetic` o `enu` y **la GCS convierte** en los dos sentidos. Ya tiene el
  conversor (`coordinateConverter.js`) y así ninguno lo reescribe.
- El caso pasa de número a nombre: `case: 1` hoy es «torre» o «vegetación» según `targetType`.

## Pedido

```json
{
  "id": "plan-7f3a",
  "missionType": "tower_inspection",
  "createdAt": "2026-12-31T10:00:00Z",
  "startAt": null,
  "frame": { "type": "geodetic" },
  "targets": [
    { "id": "tower-12", "type": "tower", "geometry": { "type": "point", "points": [{ "lat": 37.19, "lon": -6.70 }] },
      "heightM": 32, "priority": 1, "params": { "orbitPoints": 5 } }
  ],
  "settings": { "inspectionSpeed": 5, "safetyDistanceM": 10 },
  "devices": [
    {
      "id": "uav_1",
      "vehicle": { "type": "multirotor", "capabilities": ["camera"], "speeds": {}, "battery": {}, "limits": {} },
      "state": { "position": { "lat": 37.19, "lon": -6.70, "alt": 0 }, "batteryPercent": 80, "measuredAt": "2026-12-31T09:59:58Z" },
      "start": { "lat": 37.19, "lon": -6.70, "groundAmsl": 12.4 },
      "end": { "baseId": "3", "lat": 37.19, "lon": -6.70, "action": "land" },
      "missionProfile": { "params": {}, "actions": {}, "waypointParams": {} }
    }
  ],
  "environment": {
    "obstacles": [{ "id": "o1", "shape": "cylinder", "center": { "lat": 37.19, "lon": -6.70 }, "radiusM": 4, "heightM": 32, "marginM": 5 }],
    "traffic": [{ "device": "uav_7", "path": [] }],
    "weather": { "windSpeed": 6, "windGust": 9, "windFromDeg": 270, "heightM": 10, "source": "forecast", "at": "2026-12-31T10:00:00Z" },
    "terrain": null
  },
  "constraints": { "minSeparationM": 30, "batteryReservePercent": 20, "deadline": null },
  "objective": "min_time",
  "replanOf": null
}
```

| Campo | Regla |
| --- | --- |
| `targets[].id` | Obligatorio. Es **el** identificador del objetivo y vuelve igual en el plan |
| `state.batteryPercent` | `null` si no se sabe, nunca 100. El planificador lo rechaza o lo avisa |
| `start` / `end` | Separados: puede salir de una base y terminar en otra |
| `start.groundAmsl` | Cota del suelo del despegue, o `null`. Sin ella no se puede separar en vertical a dos robots ([detalle](altitude-reference.md)) |
| `environment` | Lo que no se conoce va en `null`. Una lista vacía significa «no hay» |
| `startAt` | Misión con fecha: el estado actual del robot no vale para esa hora |
| `constraints` | Las pone la GCS. El planificador puede ser más estricto, no menos |
| `replanOf` | Con qué misión se relaciona, para un relevo. Los objetivos ya hechos no se mandan |

Las zonas permitidas y prohibidas quedan fuera por ahora: la GCS no las usa para planificar.

## Respuesta

```json
{
  "id": "plan-7f3a",
  "status": "done",
  "progress": 100,
  "warnings": [{ "code": "WIND_IGNORED", "message": "El plan no tiene en cuenta el viento", "device": null }],
  "plan": {
    "version": "4",
    "tasks": [{
      "task_id": "T1", "device": "uav_1", "action": "INSPECT", "depends_on": [],
      "altitude_ref": "relative",
      "params": { "idle_vel": 5, "mode_landing": 2 },
      "wp": [{ "type": "inspection", "pos": [37.19, -6.70, 25], "yaw": 90, "target_id": "tower-12", "action": { "photo": 1 } }]
    }]
  },
  "unassigned": [{ "targetId": "tower-19", "reason": "OUT_OF_RANGE" }],
  "estimates": [{ "task": "T1", "durationS": 640, "distanceM": 2100, "energyPercent": 38 }],
  "solver": { "status": "optimal", "timeMs": 5200 }
}
```

- `plan` es el formato de misión que ya ejecuta la GCS (`server/CLAUDE.md` › Mission Planning System). No se inventa
  otro. Solo `tasks[]`: `route[]` queda para el adaptador de Smart-Flies.
- **`unassigned`**: un plan parcial es válido **si dice qué dejó afuera**. Hoy eso se pierde.
- **`estimates`**: la GCS las compara con su propia cuenta. No reemplazan su validación.

Estados: `queued`, `running`, `done`, `failed`, `cancelled`. Errores (`error.code`):

| Código | Significa | Qué hace la GCS |
| --- | --- | --- |
| `INVALID_REQUEST` | El pedido está mal | No reintenta: es un error nuestro |
| `UNSUPPORTED` | No planea eso | Ofrece otro planificador |
| `INFEASIBLE` | Está bien pedido y no tiene solución | Lo muestra con el motivo |
| `TIMEOUT` | Se acabó el tiempo sin solución | Ofrece reintentar con más tiempo |
| `INTERNAL` | Se rompió | Reintenta una vez |

## Quién es responsable de qué

| Responsabilidad | Planificador | GCS |
| --- | :-: | :-: |
| Reparto, orden y rutas | ✓ | |
| Respetar `missionProfile` y `constraints` | ✓ | verifica |
| Colisiones, separación, terreno y batería | si lo declara en `features` | **siempre verifica** |
| Decidir si se vuela | | ✓ (y el operador) |

La GCS no corrige un plan malo: lo rechaza con el motivo.

## Hoy contra ideal

| Tema | Hoy | Ideal |
| --- | --- | --- |
| Conexión | Cuatro formas | Una; Smart-Flies y `mip_planner` con adaptador hasta migrar |
| Manifiesto | Escrito a mano en el YAML | Lo da el planificador |
| Batería desconocida | Se manda llena | `null` |
| Objetivo del waypoint | Varias formas o ninguna | `target_id` obligatorio en los que inspeccionan |
| Plan parcial | Sin forma de decirlo | `unassigned` |
| Obstáculos, tráfico, viento | No se mandan | `environment` |
| Cancelar | No | `DELETE` |
| Errores | Texto | Código + mensaje |

## Orden sugerido para llegar

1. Mandar batería desconocida como desconocida. Es independiente de todo lo demás.
2. Acordar `target_id` (hay un ítem en `TODO.md`).
3. Escribir los JSON Schema de `v1` y un planificador de prueba que los cumpla.
4. Adaptador `v1` en la GCS. El primero en usarlo: `mip_planner`, que es nuestro y ya es asíncrono.
5. Migrar Smart-Flies y los agentes de eve.
