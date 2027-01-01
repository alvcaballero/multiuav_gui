# Telemetría: qué tiene que recibir la GCS de cada robot

Reglas comunes (unidades, tiempo, «sin dato») en [README.md](README.md).

La lista sale de una pregunta: **qué necesita saber la GCS para decidir**, no qué publica cada autopiloto. Cada dato
existe porque alguien lo usa: el operador, el chequeo antes de despegar, el seguimiento de la misión, los incidentes,
el relevo o el planificador.

Niveles:

- **O, obligatorio**: sin esto el robot no debería volar o moverse en una misión automática.
- **R, recomendado**: sin esto funciona, pero la GCS decide con menos información.
- **Op, opcional**: depende del equipamiento.

---

# Hoy

## Cómo entra un dato

1. El **interface** del dispositivo (`server/config/devices/interfaces/*.yaml`) declara *slots*: `battery`, `gps`,
   `attitude`… con su topic y tipo de mensaje.
2. Un **decoder** (`server/models/msgDecode.js`) convierte cada par slot + mensaje al formato común, `TelemetryPatch`
   (`server/models/positions/positionReducers.js`).
3. El resto del sistema lee ese formato y no sabe qué firmware hay detrás.

Un robot nuevo que publique un mensaje conocido solo necesita su YAML. Los slots que dependen de equipamiento (gimbal,
cámara, RTK, obstáculos) se activan por capacidad (`server/config/devices/capabilities.yaml`).

## Qué entiende la GCS

| Grupo | Campos | Notas |
| --- | --- | --- |
| Posición | `latitude`, `longitude`, `altitude`, `deviceTime` | La hora es la de la GCS al recibir |
| Posición local | `localposition` {x, y, z} ENU, `localOrigin`, `home` | |
| Movimiento | `course`, `speed` | `course` es hacia dónde apunta. `speed` incluye la vertical |
| Actitud | `attitude` {roll, pitch} | |
| Calidad GPS | `gps` {fix, satellites, hdop, hAcc, vAcc} | |
| Batería | `batteryLevel` (%) | Solo el porcentaje de una batería |
| Estado | `armState`, `flightMode`, `flightPhase`, `vtolState`, `failsafe`, `flightCheck` | Vocabulario común en `server/config/status.js` |
| Mando | `controlSource`, `controlAuthority` | Solo DJI PSDK |
| Órdenes | `commandAck`, `resultCmdAck` | |
| Misión | `wp_reached`, `missionExecState`, `missionExecWp`, `missionEvent` | |
| Obstáculos | `obstacle_info`, seis lados en metros | `null` = sin dato, 100 = libre |
| Enlace | `radio` {rssi, noise…} | Unidades propias de cada radio, no dBm |
| Carga | `gimbal`, `camera`, `sensors_humidity`, `threat` | |
| Trayectoria a bordo | `trajectory` | El formato existe, ningún interface la declara |

## Qué manda cada interface

✓ llega · ◐ parcial · – no llega

| Interface | Tipos | Posición | Rumbo | Velocidad | Batería | Armado | Modo | Fase de vuelo | Calidad GPS | Actitud | Avance de misión |
| --- | --- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |
| `px4_mavlink` | multirotor, VTOL, ala fija | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `ardupilot_mavlink` | multirotor, ala batiente | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `px4_ros2` | multirotor, VTOL, ala fija | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | **–** | ✓ | ✓ | – |
| `aerostack2` (volado solo en simulación) | multirotor | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ◐ | ✓ | ✓ |
| `dji_M300_PSDK` | multirotor | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `dji_M300` (OSDK) | multirotor | ✓ | ✓ | ✓ | ✓ | ✓ | – | ✓ | ◐ | ✓ | – |
| `dji_M210_*` | multirotor | ✓ | ✓ | ✓ | ✓ | – | – | – | ◐ | ✓ | – |
| `dji_M600` | multirotor | ✓ | ✓ | ✓ | ✓ | – | ✓ | – | ◐ | ✓ | sin misiones |
| `px4_mavros` | multirotor, VTOL | ✓ | ✓ | ✓ | ✓ | – | – | – | ◐ | – | – |
| `external_telemetry` | multirotor, ala fija | ✓ | ✓ | ✓ | ✓ | – | – | – | ◐ | – | sin misiones |
| `simulationFB` | multirotor | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ◐ | ✓ | sin misiones |
| `sjtu` | multirotor | ✓ | ✓ | ✓ | **–** | – | – | – | ◐ | ✓ | sin misiones |
| `griffin` | ala batiente | ✓ | ✓ | – | ✓ | – | – | – | ◐ | – | sin misiones |
| `usv_ros2` | USV | ✓ | ✓ | **–** | **–** | – | – | n/a | ◐ | – | – |
| `agv` | UGV | solo local | **–** | **–** | **–** | – | – | n/a | – | – | resultado de la acción |

- Calidad GPS ◐: `NavSatFix` no trae satélites ni HDOP; hay fix o precisión solo si el robot los completa.
- Avance de misión «–»: el robot no dice qué waypoint alcanzó y la GCS lo calcula por distancia. Los que corren
  nuestro nodo avisan además el final con `/GCS/FinishMission`.
- UUV: no existe el tipo de vehículo. El modelo `uuv_aerosub` se registra como `usv`, usa `usv_ros2` y la altura de su
  misión es la profundidad (0 = superficie, negativo = hacia abajo).

## Problemas de lo actual

1. **La altura no dice respecto de qué.** MAVLink y PX4 mandan altura sobre el nivel del mar. `NavSatFix` es, por
   definición, altura sobre el elipsoide. Todo cae en el mismo `altitude` y pueden diferir decenas de metros. Solo
   `aerostack2` lo declara (`altitude_datum: ellipsoid`), y la GCS no usa esa altura para comparar.
2. **La altura sobre el despegue se descarta.** Varios interfaces declaran `height_above_takeoff` y el decoder la
   ignora, siendo la que usa toda misión (`altitude_ref: relative`). Además, «relativa» no significa lo mismo en todos
   los robots: ver [altitude-reference.md](altitude-reference.md).
3. **La hora es la de llegada.** Un dato que viajó 10 s parece recién medido. Con MQTT o radio eso importa.
4. **`px4_ros2` no informa la fase de vuelo ni el estado VTOL.** Por MAVLink el mismo PX4 sí. Un VTOL por ROS 2 no
   dice si vuela sobre sus rotores o sobre el ala.
5. **La batería es solo un porcentaje.** Sin tensión, corriente ni temperatura no se ve una celda mala ni se puede
   estimar el tiempo que queda.
6. **`failsafe` no dice por qué.** El operador y el monitor saben que pasó algo, no si fue GPS, enlace o batería.
7. **`speed` mezcla horizontal y vertical.** En un ascenso puro la GCS muestra velocidad aunque el robot no avance.
8. **USV y UGV casi no informan.** Sin batería, estado ni velocidad, el chequeo antes de salir, los incidentes y el
   relevo no tienen con qué trabajar.
9. **En el UGV se pierde el rumbo**: viene en la odometría y el decoder solo toma la posición.

---

# Ideal

## Común a todos los robots

| Dato | Nivel | Campos | Frecuencia | Para qué |
| --- | :-: | --- | --- | --- |
| Presencia | O | en línea o no, avisado por el propio enlace | 1 Hz | Saber si el robot está |
| Identidad | O | tipo, modelo, firmware y versión, número de serie, capacidades instaladas | al conectar | Comprobar que es el que se registró |
| Posición | O | `lat`, `lon`, o local con su origen; `source`; precisión h/v en m | 2–5 Hz | Mapa, separación, avance |
| Rumbo | O | `heading`, hacia dónde apunta | 2–5 Hz | Mapa, cámara, maniobras |
| Movimiento | O | velocidad horizontal, vertical y dirección real de avance (`track`) | 2–5 Hz | Detectar deriva y falta de avance |
| Energía | O | `percent`; R: tensión, corriente, temperatura, minutos restantes, estado de salud, por batería | 1 Hz | Salir, volver, relevar |
| Habilitado | O | armado o motores activos, y si puede habilitarse (con el motivo si no) | al cambiar + 1 Hz | Chequeo previo |
| Modo | O | vocabulario común + código original del firmware | al cambiar + 1 Hz | Saber si está en automático |
| Quién manda | O | `PILOT`, `AUTOPILOT`, `GCS`, `ONBOARD` | al cambiar + 1 Hz | No ordenar por encima de un piloto |
| Emergencia | O | activa o no, **causa** y **qué está haciendo** (volver, aterrizar, detenerse) | al cambiar + 1 Hz | Incidentes, relevo |
| Avance de misión | O | id de la misión cargada, estado, waypoint actual y **alcanzados**, motivo de parada | al cambiar + 1 Hz | Cobertura, dependencias, relevo |
| Respuesta a órdenes | O | id de la orden, resultado, motivo del rechazo | por orden | Saber si obedeció |
| Salud | R | por componente: `ok`, `warning`, `error` y texto (sensores, motores, cámara, disco) | al cambiar + 0,2 Hz | Chequeo previo, mantenimiento |
| Mensajes | R | severidad, código, texto | por evento | Contexto para el operador y el monitor |
| Enlace | R | calidad 0–100, pérdida, latencia, tipo de enlace | 1 Hz | Anticipar un corte |
| Evidencia | R | por captura: waypoint, posición, hora, actitud del gimbal, archivo | por captura | Cobertura real; hoy se deduce del EXIF |
| Obstáculos | Op | distancia por lado, `null` sin dato, alcance del sensor | 2–5 Hz | Asistencia ante un bloqueo |
| Trayectoria a bordo | Op | puntos siguientes que el robot piensa seguir, con su marco | 1 Hz | Anticipar y guiar |
| Almacenamiento | Op | espacio libre, archivos por bajar | 0,1 Hz | No salir con el disco lleno |

Las frecuencias son para un enlace normal. Con uno angosto (radio de telemetría) alcanza con 1 Hz en posición y el
resto al cambiar. Cada slot declara la suya en `rate_hz`, y de ahí sale cuándo se lo considera perdido.

## Multirotor

Lo común, más:

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| Altura sobre el despegue | O | Es la que usan las misiones | Llega en parte y se ignora |
| Altura AMSL | O | Terreno y separación entre drones | Sin referencia declarada |
| Referencia de altura de la misión: tipo y cota | O | Volar a la altura pedida ([detalle](altitude-reference.md)) | Solo `localOrigin` en `px4_ros2` y home por MAVLink, y nadie los compara |
| Fase de vuelo (suelo, despegue, aire, aterrizaje) | O | Cerrar la misión, liberar el dron | Falta en `px4_ros2` y varios más |
| Home | O | Vuelta a casa, gasto estimado | MAVLink; en los demás se toma de la posición o del origen local |
| Actitud (roll, pitch) | R | Viento, vuelo anómalo | ✓ en la mayoría |
| Calidad GPS / RTK | R | Decidir si se inspecciona de cerca | Parcial |
| Viento estimado | R | Límites y gasto | – |
| Altura sobre el terreno | Op | Vuelo bajo, seguimiento del terreno | Solo el lado `down` de `obstacle_info`, si tiene el sensor |
| Gimbal y cámara | Op | Inspección | ✓ el gimbal; no hay estado de la cámara |

## Ala fija

Lo del multirotor, con estos cambios. No puede quedarse quieta: varias reglas pensadas para un multirotor no le sirven.

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| **Velocidad del aire** | O | Es la que la sostiene; la velocidad sobre el suelo no avisa de una pérdida | – |
| Viento estimado | O | De cara al viento tarda más y gasta más | – |
| `track` separado de `heading` | O | Con viento cruzado son distintos | Solo `heading` |
| Espera en círculo: centro, radio, sentido | R | Es su forma de «pausar» | – |
| Fase de aproximación y aterrizaje | R | Necesita pista o corredor | Solo la fase genérica |
| Acelerador (%) | Op | Gasto y pérdida de empuje | – |

## VTOL

Lo del multirotor **y** lo de ala fija, más:

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| Estado (`MC`, `FW`, en transición) | O | Cambia qué órdenes son válidas y cuánto gasta | MAVLink sí, `px4_ros2` no |
| Resultado de la transición (hecha, abortada, motivo) | O | Una transición fallida cambia toda la misión | – |
| Gasto por modo | R | Sobre rotores gasta mucho más | – |

## Ala batiente

Lo común, más altura y fase de vuelo como un multirotor. Lo específico **hay que confirmarlo con quien lo desarrolla**:

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| Velocidad del aire | O | Igual que en ala fija | – |
| Modo de vuelo (batiendo, planeando, posado) | R | Explica velocidad y gasto | – |
| Frecuencia de aleteo | Op | Salud y gasto | – |
| Sensores propios (humedad) | Op | Carga útil | ✓ `griffin` |

## USV, superficie

Lo común, sin altura ni fase de vuelo, más:

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| Batería o combustible | O | Volver a puerto | – |
| Velocidad y `track` separados de `heading` | O | La corriente lo desplaza | Solo rumbo |
| Modo y estado de los motores | O | Saber si está bajo control | – |
| Parada de emergencia | O | Seguridad | – |
| Profundidad bajo la quilla | R | No encallar | – |
| Vía de agua, achique | R | Se hunde | – |
| Actitud (roll, pitch) | R | Oleaje; un UAV que aterriza encima la necesita | – |
| Viento y corriente | R | Gasto y límites | – |
| Plataforma: libre, ocupada, apta | Op | Despegue y aterrizaje de un UAV desde el barco | – |
| Tráfico (AIS) | Op | Evitar otros barcos | – |

## UGV, terrestre

Lo común, sin altura ni fase de vuelo, más:

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| Posición en un mapa conocido | O | En interiores no hay GPS: x, y sin **qué mapa** no dicen nada | Odometría, que además deriva |
| Rumbo | O | Mapa y navegación | Llega y se descarta |
| Calidad de la localización | O | Un robot perdido sigue publicando posición | – |
| Batería y si está cargando | O | Asignar tareas | – |
| Parada de emergencia y paragolpes | O | Seguridad de personas | – |
| Estado de navegación: objetivo, distancia restante, bloqueado, recuperándose | O | Avance e incidentes | Resultado de la acción de Nav2 |
| Ruta planificada | R | Mostrarla y anticipar cruces | – |
| Carga transportada | Op | Logística | – |

## UUV, submarino

Lo común, con una diferencia de fondo: **bajo el agua no hay GPS y el enlace es acústico**, lento y con cortes. Que
pasen minutos sin datos es normal, y los tiempos de espera tienen que ser propios de este tipo.

| Dato | Nivel | Para qué | Hoy |
| --- | :-: | --- | --- |
| Tipo de vehículo `uuv` | O | Sin él no se puede aplicar nada de esta tabla | Se registra como `usv` |
| Profundidad | O | Es su altura | Solo en la misión, no como telemetría propia |
| Altura sobre el fondo | O | No chocar | – |
| Posición estimada **con su error** | O | La estimación deriva con el tiempo | – |
| Vía de agua | O | Emergencia | – |
| En superficie o sumergido | O | Define qué enlace y qué posición hay | – |
| Próximo contacto previsto | R | Distinguir silencio normal de un problema | – |
| Velocidad respecto del fondo, corriente | R | Error de posición y gasto | – |

## Formato propuesto

Un mismo objeto para todos los robots; lo que no aplica, no se manda. Hoy los campos están sueltos en `attributes`.

```json
{
  "schema": "muav.telemetry/1",
  "device": "uav_1",
  "measuredAt": "2026-12-31T10:15:30.250Z",
  "position": { "lat": 37.41, "lon": -6.0, "source": "rtk", "hAcc": 0.03, "vAcc": 0.05 },
  "altitude": { "takeoff": 32.1, "amsl": 45.3, "terrain": null },
  "motion": { "heading": 87.5, "track": 91.0, "groundSpeed": 4.9, "verticalSpeed": 0.1, "airSpeed": null },
  "attitude": { "roll": 1.2, "pitch": -3.4 },
  "energy": { "percent": 74, "remainingS": 1120, "packs": [{ "voltage": 46.1, "current": 18.2, "tempC": 31 }] },
  "state": { "armed": true, "mode": "MISSION", "modeRaw": 3, "phase": "IN_AIR", "control": "AUTOPILOT" },
  "failsafe": { "active": false, "cause": null, "action": null },
  "mission": { "id": "m-118-T1", "state": "RUNNING", "currentWp": 4, "reached": [0, 1, 2, 3] }
}
```

No hace falta que el robot mande este JSON. Es lo que tienen que producir los decoders, venga de ROS, MAVLink o MQTT.
Un robot nuevo con software propio sí debería publicarlo directamente por MQTT o ROS: se evita un decoder.

## Nivel mínimo para operar

| Nivel | Qué manda el robot | Qué permite la GCS |
| --- | --- | --- |
| 1. Visible | Presencia, posición, rumbo | Verlo en el mapa. Ninguna misión |
| 2. Comandable | + energía, habilitado, modo, quién manda, respuesta a órdenes | Órdenes y misiones con un operador mirando |
| 3. Supervisable | + emergencia con causa, avance de misión, fase, precisión de posición | Lanzamiento automático, monitor, relevo |
| 4. Inspección verificable | + evidencia por captura, salud, trayectoria a bordo | Dar por hecho un objetivo sin revisarlo a mano |

El nivel se calcularía con lo que el robot **realmente manda**, no con lo que declara su YAML. Según las tablas de
arriba, ninguno llega hoy al nivel 3 completo, porque ninguno informa la causa de la emergencia. Los más cercanos son
`px4_mavlink`, `ardupilot_mavlink` y `dji_M300_PSDK`. `usv_ros2` está en el 1 y `agv` no lo completa.
