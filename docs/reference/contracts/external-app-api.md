# API para la aplicación externa

Reglas comunes en [README.md](README.md).

La aplicación externa es el sistema del cliente. **Pide misiones y recibe resultados; no maneja robots.** No elige
waypoints ni arma, pausa o despega un dron. Si una misión vuela, cuándo y con qué robot lo deciden la GCS y su operador.

---

# Hoy

## La app pide una misión

`POST /api/missions/requests` (`/api/missions/sendTask` es el nombre viejo de lo mismo).

```json
{
  "id": 1234,
  "name": "Inspección línea 1",
  "objetivo": 1,
  "locations": [{ "name": "Linea 1", "items": [{ "latitude": 37.19, "longitude": -6.70 }] }]
}
```

| Campo | Qué es |
| --- | --- |
| `id` | El que le pone la app. Tiene que ser **numérico** |
| `objetivo` | Id del tipo de misión (`GET /api/planning/mission`) |
| `locations` | Grupos de puntos. Se aceptan también `loc`, `geo_points`, `geopoints`, `lat` y `lon` |
| `planner` | Opcional: qué planificador usar |
| `scheduledAt`, `toleranceS`, `autoLaunch`, `replan` | Opcionales: misión con fecha |
| `requestedBy` | Si falta, la GCS supone que es la app externa |

Repetir un `id` mientras esa misión está viva no crea otra. Después de terminada o fallida, cuenta como un intento nuevo.

Respuestas:

- `200 "all ok"`: pedido recibido. **También si se rechazó por no haber robots disponibles o bases asignadas.**
- `400`, `422`, `503` con `{ error, code }`: tipo de misión desconocido, planificador inexistente, caído o que no
  planea ese tipo.
- Con `scheduledAt`: `{ requestId, scheduleId }`, o `422` si no hay robots.

## La GCS le avisa a la app

Se activa con `EXT_APP=true` y `EXT_APP_URL`, `EXT_APP_USER` y `EXT_APP_PWD`. La GCS pide un token en `POST /token`
(usuario y contraseña como formulario) y lo manda como `Bearer`.

| Aviso | Cuándo | Contenido |
| --- | --- | --- |
| `POST /drones/mission/start` | Al despegar | `{ mission_id, routes: [{ deviceId, wp: [{ latitude, longitude, altitude }] }] }` |
| `POST /drones/mission/result` | Al terminar habiendo volado algo | `{ mission_id, resolution_code: 0 }` |
| `POST /drones/mission/media` | Con los archivos ya procesados | `{ mission_id, files: ["ruta…"], result: [{ deviceId, result }] }` |

Van en orden, de a uno y con 10 s de espera como máximo. Una app caída nunca frena un vuelo. Los archivos se bajan con
`GET /api/files/download/<ruta>`.

## Problemas de lo actual

1. **La API no tiene autenticación.** Cualquiera que llegue al puerto puede pedir una misión, y también comandar un
   robot: es el mismo servidor y las mismas rutas que usa la interfaz. `CORS` no protege de esto, solo limita navegadores.
2. **Latitud y longitud salen cruzadas** en `start`. Es así desde 2023: antes de corregirlo hay que saber si la app
   ya lo compensa.
3. **La app no se entera de lo malo**: rechazo, error de planificación, espera de aprobación, vencimiento, cancelación o
   misión fallida. Se queda esperando.
4. **`resolution_code` siempre es 0**, aunque parte de la misión haya fallado.
5. **Un aviso perdido se pierde**: no hay reintento ni forma de pedirlo de nuevo.
6. **Un `id` que no es un número se descarta en silencio.** La misión se hace y la app nunca recibe un aviso.
7. **La respuesta no trae el id de la GCS.** Para consultar el estado hay que buscar en la lista completa de pedidos.
8. **Los archivos no dicen a qué objetivo pertenecen.** Es una lista de rutas.
9. **`objetivo` es un número interno** de la configuración de la GCS.
10. **`/api/ExtApp/*` permite a cualquiera mandarle avisos falsos a la app** en nombre de la GCS.

---

# Ideal

Una API aparte, `/api/ext/v1`, con su propia autenticación y **solo** con lo que la app necesita. El resto de `/api` no
debería ser accesible desde afuera.

## Seguridad

| Tema | Propuesta |
| --- | --- |
| Identidad | Una credencial por aplicación, revocable. Para empezar, una clave por cabecera; OAuth2 si el cliente lo exige |
| Permisos | `missions:request`, `missions:read`, `missions:cancel`, `files:read`. Ninguno permite comandar un robot |
| Alcance | Cada app ve solo lo que pidió |
| Transporte | HTTPS siempre |
| Avisos | Firmados (HMAC del cuerpo y la hora) para que la app sepa que vienen de la GCS |
| Límites | Máximo de pedidos por minuto y de tamaño |

## Llamadas de la app a la GCS

| Llamada | Para qué |
| --- | --- |
| `GET /mission-types` | Qué se puede pedir: nombre, tipo de objetivo y parámetros con sus rangos |
| `POST /missions` | Pedir una misión |
| `GET /missions`, `GET /missions/{id}` | Estado y resumen |
| `POST /missions/{id}/cancel` | Dejar de quererla. Si ya vuela, es un **pedido** que decide el operador |
| `GET /missions/{id}/results` | Resultado por objetivo |
| `GET /missions/{id}/files`, `GET /files/{fileId}` | Archivos |
| `GET /missions/{id}/events?after={seq}` | Recuperar avisos perdidos |

### Pedir una misión

```json
{
  "externalId": "OT-2026-0118",
  "name": "Inspección línea 1",
  "missionType": "tower_inspection",
  "targets": [
    { "id": "tower-12", "name": "Torre 12", "geometry": { "type": "point", "points": [{ "lat": 37.19, "lon": -6.70 }] }, "heightM": 32 }
  ],
  "params": { "inspectionSpeed": 5 },
  "schedule": { "notBefore": "2027-01-04T09:00:00Z", "deadline": "2027-01-04T14:00:00Z" },
  "priority": "normal",
  "notes": "Revisar aisladores"
}
```

`202 { "id": "m-118", "externalId": "OT-2026-0118", "status": "received" }`. Repetir el mismo `externalId` devuelve la
misión existente (`200`); para otro intento se pide `POST /missions/{id}/retry`, así un reenvío nunca vuela dos veces.

`targets` tiene la misma forma que en la [API de planificadores](planner-api.md): el `id` que pone la app es el que
vuelve en los resultados, sin traducciones en el medio.

La app no elige planificador ni robot. Son decisiones de la GCS.

### Estados que ve la app

Menos que los internos y sin nombres de la implementación:

```
received → planning → awaiting_approval → scheduled → in_progress → completed
    └──────────┴──────────────┴───────────────┴────────────┴──────► rejected | failed | cancelled | expired
                                                           └──────► completed_partial
```

| Estado externo | De dónde sale hoy |
| --- | --- |
| `planning` | pedido `planning` |
| `awaiting_approval`, `scheduled` | fila de `MissionSchedule` |
| `in_progress` | misión `running` |
| `completed` | misión `finish` / `done` |
| `completed_partial` | misión `finish_errors`, o cobertura incompleta |
| `rejected` | pedido `refused` |
| `failed` | pedido `error` o misión `error` |
| `cancelled`, `expired` | `cancelled`; `missed` o plazo vencido |

Cada estado final trae `reason: { code, message }`: `NO_DEVICES`, `INFEASIBLE`, `REJECTED_BY_OPERATOR`, `WEATHER`,
`VEHICLE_FAILURE`, `EXPIRED`…

## Avisos de la GCS a la app

Un solo endpoint en la app, con un único formato:

```json
{
  "eventId": "ev-90122",
  "seq": 4,
  "type": "mission.completed_partial",
  "at": "2027-01-04T10:42:10Z",
  "mission": { "id": "m-118", "externalId": "OT-2026-0118", "status": "completed_partial" },
  "data": { "reason": { "code": "VEHICLE_FAILURE", "message": "uav_2 volvió por batería baja" }, "targets": { "done": 11, "pending": 1 } }
}
```

| Evento | Cuándo |
| --- | --- |
| `mission.status_changed` | Cada cambio de la lista de arriba, los malos incluidos |
| `mission.started` | Despegue: robots y hora prevista de fin |
| `mission.progress` | Objetivos hechos sobre el total. Opcional y espaciado |
| `mission.relief_started` | Otro robot completa lo que falta |
| `mission.files_ready` | Hay archivos para bajar |

Reglas de entrega:

- La app responde `2xx` rápido y procesa después.
- Si no, la GCS reintenta con esperas crecientes durante 24 h. Los avisos pendientes **se guardan en la base**, para
  que un reinicio no los pierda.
- Puede llegar repetido (se descarta por `eventId`) y se ordena por `seq`.
- Como hoy, **nada de esto frena un vuelo**.

## Resultados

Por **objetivo**, que es lo que le importa al cliente, no por robot ni por ruta:

```json
{
  "mission": { "id": "m-118", "externalId": "OT-2026-0118", "status": "completed_partial" },
  "targets": [
    {
      "id": "tower-12", "status": "done",
      "files": [{ "id": "f-551", "type": "image/jpeg", "kind": "thermal", "takenAt": "2027-01-04T10:12:03Z",
                  "position": { "lat": 37.19, "lon": -6.70, "alt": 57 }, "sizeBytes": 812333, "sha256": "…" }],
      "measures": [{ "name": "maxTemperature", "value": 61.2, "unit": "°C", "fileId": "f-551" }]
    },
    { "id": "tower-13", "status": "pending", "reason": { "code": "VEHICLE_FAILURE", "message": "…" }, "files": [] }
  ]
}
```

La base ya existe: `GET /api/missions/:id/coverage` calcula por objetivo `done`, `partial`, `pending` o `unknown`.
**`unknown` se le informa a la app como tal**: decir «hecho» sin evidencia es peor que decir «no sé». Requiere que el
plan traiga `target_id`.

## Hoy contra ideal

| Tema | Hoy | Ideal |
| --- | --- | --- |
| Autenticación de entrada | No hay | Credencial por app con permisos |
| Superficie | Toda la API de la GCS | Solo `/api/ext/v1` |
| Id de la app | Numérico | Texto |
| Respuesta al pedido | `"all ok"` | Id, estado y motivo |
| Avisos | Inicio, fin y archivos | Todos los cambios de estado |
| Entrega | Un intento, en memoria | Reintentos, guardado y recuperable |
| Resultado | Código 0 | Estado final con motivo, por objetivo |
| Archivos | Lista de rutas | Con objetivo, fecha, posición y tipo |

## Orden sugerido para llegar

1. **Cerrar la entrada**: autenticación y dejar expuesto solo lo de la app. Es el riesgo mayor.
2. **Acordar con quien mantiene la app** las coordenadas cruzadas y el significado de `resolution_code`.
3. Avisar los finales malos y devolver el id. Se puede hacer con el contrato viejo.
4. `/api/ext/v1` junto a la vieja, con avisos guardados y reintentos.
5. Resultados por objetivo, cuando los planes traigan `target_id`.
6. Quitar `sendTask` y `/api/ExtApp` cuando la app haya migrado.
