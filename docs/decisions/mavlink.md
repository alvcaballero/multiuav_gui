# MAVLink protocol — plan (CERRADO 2026-10-26)

**Estado:** F0–F6 hechas. Lo que queda (enlaces serie/SiK, timeouts por enlace, pruebas en SITL de KillMotors,
gimbal y pausa en PX4, formularios en el navegador) está en `TODO.md` › MAVLink. Este archivo queda como
registro: decisiones, mediciones en SITL y hallazgos; el código lo cita por sección (`› Resultados F0`, `› F0`,
`› F4`). Cómo funciona hoy, con sus archivos, slots, endpoints y tablas de modos, está en `server/CLAUDE.md` ›
MAVLink Protocol y en el código: el diseño de cada fase se recortó de acá porque lo repetía. Cada `Estado Fn`
conserva lo que se aprendió al hacerla.

Cuarto protocolo de device (`protocol: 'mavlink'`), al lado de `ros`, `robofleet` y `mqtt`.
Objetivo: un drone PX4 o ArduPilot conectado por MAVLink (UDP/TCP o radio SiK por serie) tiene
la misma funcionalidad que un PX4 por ROS2: telemetría en el mapa, estado canónico, comandos de
vuelo, gimbal, misiones con seguimiento de waypoints y el inspector de mensajes raw.

## Decisiones tomadas

| Tema | Decisión |
|---|---|
| Librería | `node-mavlink` 2.x (`github.com/ArduPilot/node-mavlink`, LGPL). Mensajes pregenerados (`minimal`, `common`, `ardupilotmega`) |
| Firmware | PX4 **y** ArduPilot (Copter) desde el principio |
| Enlaces | UDP, TCP y serie (radios SiK) desde el principio → dependencia `serialport` (nativa, trae prebuilds) |
| Identidad GCS | `sysid 255`, `compid 190` (MAV_COMP_ID_MISSIONPLANNER), las mismas que ya usa `vehicleCommand.js` |
| Device ↔ vehículo | `systemId` en `device.attributes`. Un sysid desconocido se loguea y se ignora, nunca se auto-crea un device |
| Altitud de los wp | Se planeó `pos[2]` AMSL → `MAV_FRAME_GLOBAL`; hoy es relativa al despegue (ver R1) |
| StopMission | Hold (no RTL). `ReturnHome` sigue siendo su propio comando |
| Versión del protocolo | Se envía MAVLink v2, se aceptan v1 y v2 al parsear |
| Firmware = dato del mensaje | PX4 y ArduPilot difieren en modos, en la semántica de algunos MAV_CMD y en la misión (home en seq 0): no se resuelve con un branch por nombre de categoría (regla de `msgDecode`). El dialecto es el msgType del endpoint (Estado F3), y un autopilot desconocido rechaza el comando |

**MAVLink no transporta mensajes ROS.** MQTT y robofleet reusan `msgDecode`/`msgEncode` porque llevan la misma
forma de mensaje; acá cada mensaje MAVLink se declara como un pseudo-msgType `mavlink/<MENSAJE>` y entra en los
mismos registries, así `commandsModel`, `missionModel`, `positions` y el cliente no se enteran del protocolo.

## Fases

### F0 · Spike con SITL (sin código de producción)

Script suelto en el scratchpad, contra PX4 SITL multi-vehículo y ArduPilot `sim_vehicle.py`:

- [x] Parsear por UDP. Resultado: un pipeline por remote, no por socket (ver Resultados F0).
- [x] Escribir. Resultado: `protocol.serialize()` + `socket.send` para UDP; `send(stream)`
      para serie y TCP.
- [ ] `COMMAND_LONG` vs `COMMAND_INT`: confirmar cuál acepta cada firmware para
      `DO_REPOSITION` y `NAV_TAKEOFF` (ArduPilot solo acepta `DO_REPOSITION` por `COMMAND_INT`).
- [x] `SET_MESSAGE_INTERVAL` (MAV_CMD 511): verificado en PX4, falta ArduPilot. `REQUEST_DATA_STREAM` está
      deprecado: no se usa.
- [ ] Medir la diferencia entre la altitud AMSL de `GLOBAL_POSITION_INT.alt` y lo que guarda
      hoy la GCS como `pos[2]` (riesgo R1).

#### Resultados F0 (2026-10-21, PX4 1.18.0 SITL, `node-mavlink` 2.3.0, Node 20)

Spike: `scratchpad/f0/spike.mjs`. Solo comandos inofensivos; no se armó ni se voló.

Verificado:

- **Import ESM**: `import { ... } from 'node-mavlink'` funciona (named exports desde CJS).
- **Header**: los campos son `header.sysid` / `header.compid` / `header.msgid`. **No existen
  `srcSystem`/`srcComponent`**: con esos nombres el registro queda indexado por `undefined` y
  todos los drones colapsan en una sola entrada.
- **`CommandLong` / `CommandInt` usan `_param1…_param7`.** Asignar `m.param1` no da error: crea
  una propiedad suelta y **por el cable sale 0**. Es la trampa más peligrosa: un
  `DO_REPOSITION` con param5/6/7 en 0 va a lat 0, lon 0. Son las únicas dos clases con `_`
  (`MissionItemInt` usa `param1..4` normales). Mitigación obligatoria:
  - Un único builder de comandos que escriba `_paramN`.
  - Un test que serialice → parsee y compare cada param.
- **Dialectos**: `AutopilotVersion` está en `standard`, no en `common`. El REGISTRY tiene que
  incluir `minimal + standard + common + ardupilotmega`.
- **Enviar**: `protocol.serialize(msg, seq)` devuelve el `Buffer`. Para UDP alcanza con
  `socket.send(buf, port, addr)` y un `seq` por enlace (`& 0xff`); no hace falta un `Writable`.
  `send(stream, …)` queda para serie y TCP.
- **Recibir por UDP**: el pipeline `Splitter → Parser` procesa **sincrónicamente** dentro de
  `write()`, así que un `rinfo` guardado en una variable compartida llega tarde. Diseño
  correcto: **un pipeline por remote** (`address:port`), con el remote en el closure. Ni uno
  por datagrama ni uno por socket.
- **`MavEsp8266`** (helper UDP de la librería) guarda un solo remote: no sirve para multi-drone.
- **PX4 SITL** sale del puerto local 18570 (instancia 0) hacia 14550, a ~44 Hz en
  ATTITUDE / GLOBAL_POSITION_INT / LOCAL_POSITION_NED. Solo compid 1. Hay mensajes fuera de
  los dialectos cargados (#441), que se cuentan pero no se decodifican.
- **HEARTBEAT** en Hold: `autopilot=PX4`, `baseMode=29`, `customMode` main 4 / sub 3
  (AUTO.LOITER).
- **`SET_MESSAGE_INTERVAL`**: ACCEPTED, el rate pasa de 48 → 1.7 Hz, y con param2 = 0 vuelve
  al default.
- **`REQUEST_MESSAGE`**: ACCEPTED por `COMMAND_LONG` y por `COMMAND_INT`, y el mensaje llega.
  Un MAV_CMD inexistente responde `UNSUPPORTED`.
- **AUTOPILOT_VERSION.capabilities** = `0x4e8ff`: MISSION_INT, COMMAND_INT, MAVLINK2 y
  MISSION_FENCE presentes. Sirve para detectar el soporte al descubrir el vehículo.
- **R1 no se puede medir en SITL**: `GPS_RAW_INT.altEllipsoid == alt` (el simulador no modela
  el geoide). El home del SITL está en 43.47, -8.18 (Galicia), donde la ondulación real ronda
  los +55 m. Hay que medirlo con hardware.

#### Resultados F0 de vuelo PX4 (`scratchpad/f0/flight_px4.mjs`, 12/12 OK)

- **`CommandInt`: `x`/`y`/`z` son `_param5`/`_param6`/`_param7`.** Es la misma trampa que
  `_paramN`, y se manifestó en vuelo: PX4 recibió lat 0, lon 0, alt 0. Para Takeoff, navigator
  trata (0,0) como "posición actual", y el ACK fue ACCEPTED aunque no despegó ("Already higher
  than takeoff altitude"). **El ACK no detecta este bug**: solo lo detecta el test de ida y
  vuelta, que pasa a ser **bloqueante** para F3.
- **Armar sin heartbeat previo de la GCS** → `TEMPORARILY_REJECTED`. Tras ~1 s de heartbeats,
  PX4 emite "GCS connection regained" y arma. El server no manda comandos a un vehículo
  descubierto hasta haberle enviado heartbeats durante ≥ 1 s.
- **Posicionales: siempre `COMMAND_INT`.**

  | | Error final | Tiempo hasta llegar |
  |---|---|---|
  | `DO_REPOSITION` por `COMMAND_LONG` (float32, 0.18 m de cuantización en este lat/lon) | 0.94 m | 36 s |
  | `DO_REPOSITION` por `COMMAND_INT` | 0.05–0.10 m | 9–14 s |

  `NAV_TAKEOFF` funciona por los dos.
- **`NAV_TAKEOFF` en PX4: param7 / `z` es altitud AMSL** (frame `MAV_FRAME_GLOBAL`). El modo
  pasa por AUTO.TAKEOFF (sub 2) y termina en AUTO.LOITER (sub 3).
- **`DO_REPOSITION`** con param1 = -1 (velocidad por defecto) y param2 = 1 (cambiar de modo)
  deja el vehículo en AUTO.LOITER.
- **Hold**: `DO_SET_MODE [1, 4, 3]` → ACCEPTED y el HEARTBEAT confirma main 4 / sub 3.
- **Land**: `NAV_LAND` con lat/lon NaN aterriza en el sitio. "Landing detected" y auto-disarm
  a los ~2 s.
- **RTL**: sube a 30 m sobre el destino (`RTL_RETURN_ALT`), vuelve y aterriza. Aterrizó a
  28 m del home *original* porque **PX4 redefine el home en cada armado**. El home de la GCS
  tiene que salir de `HOME_POSITION` (se re-pide tras cada armado), nunca de la primera
  posición vista. Ojo con `SetLocalOrigin` (comando local, antes `SaveHome`) para devices MAVLink.
- **ACK**: los 10 comandos respondieron `ACCEPTED` en < 1 s y ninguno usó `IN_PROGRESS`. El
  ACK significa "aceptado", no "completado". Que el comando se cumplió (altura alcanzada,
  aterrizado, posición) lo observa la telemetría, como ya hace `missionSignals`. El gateway
  devuelve success con el ACK y no espera a la maniobra.

Pendiente de F0 (requiere armar y volar el SITL, o hardware):

- [x] `NAV_TAKEOFF` y `DO_REPOSITION` por `COMMAND_LONG` vs `COMMAND_INT` en PX4.
- [x] ArduPilot (ver Resultados F0 ArduCopter).
- [x] Multi-vehículo PX4 + ArduPilot en el mismo puerto (`multi.mjs`). PX4 sysid 1 desde
      :18570 y ArduCopter sysid 2 desde :53383 llegan al mismo socket 14550. El pipeline por
      remote los separa, y `REQUEST_MESSAGE` a cada sysid devuelve la versión de cada uno
      (1.18.0 / 4.7.2).

**PX4 ignora el frame de `COMMAND_INT` en Takeoff: verificado en vuelo, no solo en el código**
(`takeoff_rel_px4.mjs`). `NAV_TAKEOFF` por `COMMAND_INT`, frame `GLOBAL_RELATIVE_ALT`, `z = 10`:

- ACK `ACCEPTED`, y a continuación "Already higher than takeoff altitude".
- Pico relAlt 0.0 m; auto-disarm a los 11 s.

O sea, PX4 leyó 10 m **AMSL**. `VehicleCommand.msg` no tiene campo `frame`: se pierde en
`mavlink_receiver.cpp:701`. **No hay regla única de frame para el Takeoff guiado**: con frame
relativo en los dos firmwares, PX4 se queda en tierra con un ACK de éxito. Distinto es el
**item de misión** (`MISSION_ITEM_INT`), que conserva su frame en los dos firmwares (a
verificar en F4).

**F0 cerrado** (salvo serie/SiK, que se posterga hasta tener hardware).

#### Resultados F0 ArduCopter (4.7.2 SITL en Docker, `scratchpad/ardupilot/Dockerfile`)

`flight_ardupilot.mjs`: todos los pasos OK. `takeoff_amsl_ardupilot.mjs`: confirma el DENIED
con frame GLOBAL.

- **Imagen**: no hay imagen oficial de ArduPilot SITL ya compilada. Se compila `Copter-4.7.2`
  desde el repo oficial sobre `ardupilot/ardupilot-dev-base`.
- **`SYSID_THISMAV` se renombró a `MAV_SYSID` en 4.7.** La conversión de legado solo migra el
  valor guardado; un archivo de defaults con el nombre viejo **se ignora sin aviso** y el
  vehículo queda en sysid 1 (choca con el PX4). Documentarlo para los operadores.
- **De fábrica no manda telemetría**: solo HEARTBEAT, STATUSTEXT y PARAM_VALUE (en PX4: ~25
  mensajes, varios a 44 Hz). MAVProxy y QGC piden los streams al conectar. Sin
  `SET_MESSAGE_INTERVAL`, un device ArduPilot aparece online y nunca se mueve en el mapa.
  - Los 6 intervalos pedidos (GLOBAL_POSITION_INT, EXTENDED_SYS_STATE, HOME_POSITION,
    SYS_STATUS, VFR_HUD, BATTERY_STATUS) dieron ACCEPTED.
  - **Los intervalos viven mientras corre el proceso**: no sobreviven a un reboot. El server los
    re-pide en cada (re)descubrimiento, después de un timeout de heartbeat.
- **Armado**: los primeros ~30 s responde `FAILED` (EKF/GPS sin converger; el motivo va por
  STATUSTEXT "PreArm: …"). PX4 usa `TEMPORARILY_REJECTED` para "falta GCS". Ninguno de los dos
  pone el motivo en el ACK, así que **el gateway adjunta al error los STATUSTEXT que llegaron
  en la ventana del comando**. Si no, el operador ve un "FAILED" sin explicación.
- **HEARTBEAT**: `autopilot=ARDUPILOTMEGA`, `baseMode` = 81 desarmado. El bit SAFETY_ARMED
  funciona igual que en PX4. `customMode` es el número de modo de Copter directo (GUIDED 4,
  LOITER 5, RTL 6, LAND 9).
- **Home**: igual que PX4, se redefine en cada armado (el RTL volvió al punto del 2º armado,
  a 28 m del original).
- **AUTOPILOT_VERSION**: `fw 4.7.2`, capability COMMAND_INT presente.
- [ ] Serie / SiK (sin hardware conectado).
- [ ] Multi-vehículo: hay una sola instancia de PX4 corriendo.

### F1 · Transporte, presencia, heartbeat

Hecho salvo serie (con SiK). Lo que se aprendió:

- **Presencia**: solo cuenta el HEARTBEAT del autopiloto (`autopilot != INVALID`, `type != GCS`); se ignoran
  componentes, otra GCS y sysid 0/255. Offline tras 5 s. Los componentes (cámara, gimbal) se aceptan para sus slots.
  - Un sysid vivo que aparece por otra ruta conserva la primera y se loguea como posible `MAV_SYS_ID` duplicado
    (puede ser un sysid duplicado, o la misma radio por dos caminos). Si la ruta anterior ya está offline, se adopta
    la nueva (ArduPilot reinicia con otro puerto efímero).
  - El `status` del device sigue saliendo de `DeviceHealthMonitor` (`deviceTime` de la posición), no de la presencia.
- **Heartbeat de GCS**: 1 Hz, uno por ruta. PX4 (`NAV_DLL_ACT`) y ArduPilot (`FS_GCS_ENABLE`) lo exigen para armar y
  para no disparar el failsafe de GCS. `gcsHeartbeatSince` marca desde cuándo lo recibe cada vehículo; no se manda
  ningún comando hasta ≥ 1 s después.
- **Inspector raw**: el slot es el subscriber de la categoría cuyo `messageType` es `mavlink/<MSG>`. El decode es lazy,
  en el thunk. `toPlain` usa los nombres del spec y convierte los BigInt (el `JSON.stringify` del WS tira con BigInt).
- **`create()` ya no intenta suscribir en ROS un device MAVLink** (antes respondía "Ros no está conectado" aunque el
  device quedara creado).
- **Bug evitado**: el cache `sysid → device` guarda la promesa. Si guarda el resultado, cada paquete que llega
  mientras la primera consulta está en vuelo lanza otra (`MqttServer._getDevice` tenía ese defecto y ya está
  arreglado).
- **Verificado contra los dos SITL a la vez** (`scratchpad/f1/live.mjs`, `MavlinkServer` de producción): los dos
  online por 14550, PX4 respondió "GCS connection regained" y el inspector entrega JSON válido.

### F2 · Telemetría

Hecho. El watchdog espera **todos** los subscribers de la categoría: los slots por evento (`vehicle_command_ack`,
STATUSTEXT, MISSION_ITEM_REACHED) llevan `watchdog: false`, o se reportan como `missing`.

#### Estado F2 (2026-10-21): hecho, salvo `mission_state` (va con F4)

- **Las tablas de modos se verificaron contra `px4_custom_mode.h` y `ArduCopter/mode.h`**: la de PX4 escrita de
  memoria estaba corrida (el enum cuenta implícitamente desde 1). Un ArduPilot que no es multirotor da OTHER: Plane
  numera distinto. EXTENDED_SYS_STATE y COMMAND_ACK reusan `px4FlightPhase` / `px4CommandResult`, porque son los enums
  MAVLink.
- **SiK**: el ancho de banda real ronda los ~1–2 KB/s útiles a 57600, así que los rates por defecto de la categoría
  tienen que ser bajos: posición 2–4 Hz, el resto 1 Hz, y gimbal/attitude solo si hace falta.
  - `home_position` (0.5 Hz) lleva `timeout_s: 10`: con el timeout por defecto de 5 s, dos mensajes perdidos en SiK
    harían oscilar al watchdog.
- **Decoders** (reciben la vista `toPlain`: nombres del spec, enteros del cable):
  - GLOBAL_POSITION_INT: con 0/0 (sin fix) devuelve `null`, para no dibujar el vehículo en el golfo de Guinea.
  - `hdg` = 65535 no pisa el `course`.
  - BATTERY_STATUS: solo la batería con id 0, y −1 (desconocido) se descarta.
  - El gimbal comparte la matemática con el decoder de `px4_msgs` (`gimbalFromAttitudeStatus`).
- **Home**: SubscriberKey `home_position` y reducer `home`, así el home de la GCS sigue al del autopiloto, que cambia
  en cada armado.
- **Streams**: al pasar a online se pide `SET_MESSAGE_INTERVAL` para cada slot con `rate_hz`. Cada 2 s se vuelve a
  pedir lo que no llega (nunca visto, o en silencio durante 3 periodos), con 5 s mínimo entre reintentos. Un ACK que
  no es ACCEPTED se loguea (rate-limited).
- **Ingesta**: la vista plana se construye una sola vez por mensaje declarado, y esa misma va al inspector, al
  watchdog y al decoder. El HEARTBEAT de un componente (cámara) sobre el sysid del vehículo se descarta: no es el
  estado del vehículo.
- **`UdpLink` sin `reuseAddr`**: con él, una segunda GCS hace bind al mismo puerto sin error y el kernel reparte los
  datagramas entre las dos. Ahora falla con `EADDRINUSE`.
- **Verificado contra los dos SITL** (`scratchpad/f2/live.mjs`, categorías y decoders reales):
  - ArduCopter pasó de no mandar telemetría a mandar exactamente los rates pedidos.
  - PX4 bajó de ~50 Hz a 3.8–3.9 Hz en posición.
  - Estado, home y gimbal decodificados en los dos.
- **Observación abierta**: en la primera corrida, PX4 mandó **solo HEARTBEAT** durante 12 s
  (el resto de sus slots en 0). No se reprodujo en 4 corridas más, 3 de ellas desde los rates
  de fábrica. Hipótesis no verificada: un trabón del simulador. Los streams de PX4 se mandan
  cuando se actualiza el topic uORB, y el heartbeat sale igual. En la corrida 2 todos los slots
  de PX4 bajaron juntos a 0.92 Hz. Con un vehículo real, el watchdog lo marca como `stale`.

### F3 · Comandos

Verificado en SITL (PX4 1.18.0, ArduCopter 4.7.2), salvo lo marcado como *sin verificar*:

| Comando | PX4 | ArduPilot Copter |
|---|---|---|
| Hold | `DO_SET_MODE [1, 4, 3]` (AUTO.LOITER) | `DO_SET_MODE [1, 17]` (**BRAKE**). LOITER sigue el stick de throttle y sin RC **baja hasta el piso** (visto en F4) |
| Takeoff | `COMMAND_INT`, `z` = AMSL actual + h. **El frame se ignora** (`mavlink_receiver.cpp:701` copia `z` → param7) | Primero `DO_SET_MODE [1, 4]` (GUIDED), armar, y `COMMAND_INT` **frame `GLOBAL_RELATIVE_ALT`**, `z` = h. Con cualquier otro frame responde `DENIED` (`GCS_MAVLink_Copter.cpp`, `handle_MAV_CMD_NAV_TAKEOFF`). lat/lon se ignoran |
| MoveRelative | `DO_REPOSITION` por `COMMAND_INT`, `z` AMSL | `DO_REPOSITION` por `COMMAND_INT`, frame `GLOBAL` (AMSL) o `GLOBAL_RELATIVE_ALT`: los dos funcionan. Por `COMMAND_LONG` → `UNSUPPORTED`. Requiere GUIDED |
| Land | `NAV_LAND` (lat/lon NaN = en el sitio) | `NAV_LAND` → pasa a modo LAND (9) |
| ReturnHome | `NAV_RETURN_TO_LAUNCH` | `NAV_RETURN_TO_LAUNCH` → modo RTL (6). Al desarmar sigue en RTL |
| KillMotors | `COMPONENT_ARM_DISARM` param2 = 21196 (*sin verificar en vuelo*) | igual (*sin verificar en vuelo*) |
| Gimbal | gimbal manager v2 (*sin verificar*) | gimbal manager (4.4+), fallback `DO_MOUNT_CONTROL` (*sin verificar*) |

**El mismo número significa cosas distintas**: `NAV_TAKEOFF` param7 = 110 es "110 m AMSL" en
PX4 y "110 m sobre el home" en ArduPilot. El dominio ya está bien definido
(`Takeoff.altitude` = altura sobre la posición actual, `command_schema.yaml`). Cada dialecto
convierte desde ahí: PX4 suma la AMSL actual, ArduPilot la usa tal cual. Un test por dialecto
verifica la conversión.

**Regla para Reposition** (la misma en los dos): `COMMAND_INT`, frame `GLOBAL`, `z` AMSL. Los comandos con lat/lon
van por `COMMAND_INT`, los demás por `COMMAND_LONG`.

Decisiones: `target_system` = `systemId` del device, **nunca 0** (broadcast): un KillMotors llegaría a todos los
vehículos del enlace. No se hizo el refactor a unidades de spec que el plan proponía: `vehicleCommand.js` sigue
emitiendo semántica uORB (yaw en radianes) y `mavlinkCommand.js` la adapta por dialecto.

#### Estado F3 (2026-10-21): hecho

- **Dialecto = msgType del endpoint** (`publishers.vehicle_command`: `mavlink/PX4_COMMAND` o
  `mavlink/ARDUPILOT_COMMAND`), no el heartbeat. Esto cambia lo que decía el plan: el encoder se
  elige por msgType, como en el resto del registry, y el set de comandos no depende de que haya
  telemetría. `MavlinkServer.sendCommand` **rechaza sin enviar** si el `autopilot` del heartbeat
  no coincide con el dialecto: un device mal categorizado da un error claro en vez de un Takeoff
  con la semántica de altura equivocada. Para los decoders sigue valiendo el heartbeat.
- `models/commands/mavlinkCommand.js` arma descriptores puros (`kind: long|int`), y
  `mavlinkMessages.toCommandMessage` los convierte. `commandLong` / `commandInt` son el único
  lugar que escribe `_paramN`.
- **Verificado en el código, además de en SITL**: PX4 toma el yaw de `DO_REPOSITION` en
  **radianes** también por MAVLink (`navigator_main.cpp` copia param4; el spec dice grados).
  ArduCopter **ignora** ese yaw (`set_destination(..., use_yaw=false)`), así que `MoveRelative`
  con `dyaw` agrega un `CONDITION_YAW` en grados.
- Gimbal solo en PX4 (CONFIGURE + PITCHYAW, componente 0). En ArduPilot no se ofrece: el SITL no
  tiene montura y no está verificado.
- **Envío**:
  - espera ≥ 1 s de heartbeat de GCS (hasta 3 s);
  - ACK correlacionado por comando, ignorando los ACK dirigidos a otra GCS;
  - IN_PROGRESS mantiene la espera (máx. 15 s);
  - sin ACK, 3 intentos de 1.5 s con `confirmation++`;
  - en un rechazo, se adjuntan los STATUSTEXT de severidad ≤ WARNING desde el envío, con 300 ms
    de gracia;
  - los STATUSTEXT en chunks (> 50 caracteres) se re-ensamblan por `id` sin recortar en los
    cortes.
- `test-mavlink.js`: 65 tests.
- **E2E en SITL** por `commandsModel.sendCommand` (schema → registry → gateway → server), con
  los dos drones en paralelo y la DB en memoria (`scratchpad/f3/e2e.mjs`):
  - PX4: 12/12.
  - ArduCopter: todos los comandos OK, incluido `CONDITION_YAW` (giro exacto de 90°). El motivo
    de un rechazo llega al operador (`FAILED — Arm: Land mode not armable`).
- **Abierto: ArduCopter no arma después de Land/RTL.** Se queda en LAND/RTL, que no son modos
  armables. PX4 vuelve solo a Hold. Opciones:
  - (a) `Arm` en ArduPilot = `[GUIDED, ARM]`: paridad con PX4, pero cambia el modo al armar;
  - (b) dejarlo así: el operador manda Hold antes de Arm, y el motivo ya le llega.

  **Decisión del usuario (2026-10-21): (b), se deja así.**
- **Bug previo encontrado (no es de MAVLink, sin arreglar)**: `positionsModel.getByDeviceId`
  es `async`, y tres lugares lo llaman sin `await` y leen campos de la `Promise`:
  - `missionSignals.signalFlightState`: las anomalías DISARMED / RTH / ON_GROUND nunca se
    detectan;
  - `signalAutopilotFeedback`: `wp_reached` nunca se lee, y **F4 lo necesita**;
  - `events.js:50`: los eventos se guardan sin posición.

  **Arreglado (2026-10-21, a pedido del usuario)**: `positionsModel.getByDeviceId` es
  sincrónico. `test/test-mission-signals.js` falló antes del fix (3/4) y pasa después.
  Consecuencias, en todos los protocolos:
  - las anomalías ahora se emiten a la UI (son informativas, no disparan acciones);
  - `wp_reached` con confianza alta **avanza la task** y, en el último waypoint, la completa
    (`missionWpTracking`). Era el diseño previsto, pero nunca había corrido: vigilar a los
    devices con `muav_state_machine` (CATEC/DJI) en la próxima misión real;
  - los eventos se guardan con la posición del device.

### F4 · Misiones

Dos invariantes del diseño que el código cita: **el seq 0 de ArduPilot es el home** (lo que se sube ahí lo pisa el
firmware, así que el encoder mete un item de relleno solo para ArduPilot), y **el mapa `seq MAVLink → índice de wp de
la task`** se guarda por device al subir, porque los items extra (speed, yaw, gimbal, foto, home) corren la
numeración y sin el mapa `wp_reached` miente y el DAG de tasks se completa antes de tiempo o nunca.

#### Estado F4 (2026-10-21): hecho en ArduCopter, falta validar PX4 en vuelo

- Todos los comandos MAVLink se registran por **(key, msgType)**: con varios endpoints que comparten msgType,
  Takeoff solo por msgType también matchearía `command_mission`.
- **Perfil `mavlink` de `mission_schema.yaml`** (familia `MAVLINK_SYMBOLS`): solo lo volado en SITL (`mode_yaw` AUTO
  y WAYPOINT_CUSTOM, `mode_trace` STRAIGHT_AND_STOP, `mode_landing` hover/home/land, acciones stay, photo, video
  start/stop, yaw y gimbal; sin `max_vel`). El resto se filtra de la UI y el encoder lo **rechaza** si igual llega.
- **`missionEncodeMavlink.js`**: yaw en PX4 en param4 de NAV_WAYPOINT; en ArduPilot con `CONDITION_YAW` después.
  - **ArduPilot rechaza la subida entera si un param es NaN** donde
    `AP_Mission::sanity_check_params` no lo permite (solo param4 de NAV_WAYPOINT/TAKEOFF/LAND,
    entre otros). El item de gimbal con yaw/rates NaN dio `INVALID_PARAM2`; en ArduPilot va
    `[pitch, 0, 0, 0]`.
- **Subida** (`MavlinkServer._uploadMission`): COUNT → items a pedido → ACK, con reintentos de 1.5 s ×5 y reenvío de
  COUNT o del último item; una subida nueva cancela la anterior; un rechazo trae `MAV_MISSION_RESULT` + STATUSTEXT.
  - Al aceptarse guarda `wpSeqs` y **resetea `wp_reached` a 0**. En SITL, T2 arrancó con el
    `wp_reached=3` de T1 en la caché; con una ruta más larga, el tracking lo habría saltado sin
    volar.
- **Progreso y fin**:
  - `MISSION_ITEM_REACHED` → `wp_reached` = índice + 1; los items extra no cuentan.
  - Fin = último waypoint (hover), o último waypoint + desarmado (home/land).
  - Se avisa a `missionController.deviceFinishMission`.
  - ArduPilot no reporta el NAV_TAKEOFF como alcanzado: `wp_reached` salta de 0 a 2, y el salto
    de alta confianza lo absorbe.
- **Start**: PX4 `[ARM, AUTO.MISSION]` (falta verificar en vuelo); ArduPilot
  `[GUIDED, ARM, MISSION_START]` (verificado).
- **Pause/Stop** = Hold (en ArduPilot, **BRAKE**). **Resume** = PX4 AUTO.MISSION, ArduPilot
  AUTO.
- **Corrección de F3 — Hold en ArduPilot era inseguro.** LOITER usa el stick de throttle
  (`mode_loiter.cpp`: `get_pilot_desired_climb_rate_ms`). Sin RC, o con el throttle abajo,
  **desciende**: en SITL una misión pausada bajó de 12 m al piso y después no pudo reanudar
  ("Auto: Missing Takeoff Cmd"). El "Hold OK" de F3 era un falso positivo: verificaba el modo,
  no la altura. Ahora es BRAKE (autopilot, ignora al piloto; su timeout a LOITER solo lo activa
  el botón de los Solo).
- **Bug previo arreglado: máquina de estados trabada sin descarga de archivos.** Un device sin
  `CameraFileDownload` se quedaba para siempre en `UAVDownloadFiles` (no hay `onDone`) y el
  scheduler lo mantenía ocupado. Ahora `shouldDownloadFiles` devuelve `false` y la máquina va
  por `FinishWithoutDownload` → END. Afecta a todo device sin descarga, no solo MAVLink.
- **Bug arreglado: cache de "no encontrado" de 30 s.** Un device creado con el vehículo ya
  conectado tardaba hasta 30 s en aparecer. Ahora un miss se cachea 3 s.
- Tests: `test-mavlink.js` (83), `test-task-dispatcher.js` (+1), `test-mission-signals.js`.
- **E2E ArduCopter por el flujo manual** (`scratchpad/f4/e2e_mission.mjs ardu`): T1 (hover) →
  T2 (land, mismo device, `depends_on`). T1 voló 3 waypoints y llegó a END. El device se liberó
  y T2 se subió y arrancó **en el aire**, aterrizó y llegó a END. Misión `finish`.
- **E2E pausa** (`scratchpad/f4/pause_resume.mjs ardu`): Pause (Hold, 0.37 m de deriva en 6 s a
  12 m), Resume (sigue hasta el waypoint siguiente) y Stop (Hold a 12 m): OK.
- **PX4 en vuelo (2026-10-21, SITL 1.18.0, mundo `template_obstacles`)**: `[ARM, AUTO.MISSION]`
  desde tierra, el NaN del gimbal y el `NAV_TAKEOFF` en `MAV_FRAME_GLOBAL` (AMSL) funcionan. El
  "no despega" eran **dos bugs de PX4, ninguno del frame ni de MISSION_START**:
  1. **El cursor de misión sobrevive entre misiones.** Todos los `MISSION_ITEM_INT` salían con
     `current: 0`, así que PX4 deja `_transfer_current_seq = -1` (`mavlink_mission.cpp`) y el
     navigator lo reemplaza por el índice anterior (`mission_base.cpp:101`). Con la misión previa
     terminada en su último item, la nueva arranca ahí: `Mission finished, landed`, `No valid
     mission available, refusing takeoff` y desarme automático a los ~10 s. La primera misión
     tras un arranque limpio volaba, por eso parecía intermitente. **Fix**: el encoder marca el
     item 0 como `current` (solo PX4).
  2. **`MISSION_ITEM_REACHED` de PX4 no trae el seq del waypoint.** Reporta el cursor
     (`set_mission_item_reached`) después de haber corrido los items sin posición que siguen
     (velocidad, gimbal, foto, RTL). Con `wpSeqs [0, 2, 6]` y RTL en 7 llegaron 1, 5 y 7: ninguno
     calzaba, `wp_reached` no avanzaba y la misión nunca se cerraba. **Fix**:
     `_waypointReached`: en PX4 el seq pertenece al waypoint cuyo grupo lo contiene; en
     ArduPilot sigue siendo exacto. PX4 repite el último reached cada segundo: se deduplica.
  - Mi primera ruta de prueba chocó con `wall_1` (y=15, 15 m de alto): `Attitude failure
    (roll)`. En ese mundo las rutas de prueba van al **este** (norte tiene paredes).
  - **E2E**: PX4 (RTL) → ArduCopter (land), sobre un PX4 que ya había volado varias misiones:
    T1 y T2 `end`, misión `finish`. `e2e_mission.mjs ardu` y `pause_resume.mjs ardu`: OK.
  - Tests: `test-mavlink.js` (85); los dos nuevos fallan sin su fix.
  - **Pendiente**: pausa/resume en PX4 (`pause_resume.mjs px4`), fuera de este alcance.

### F5 · Formulario del device y filtro por protocolo

Hecho (Estado F5, 2026-10-21), falta probarlo en el navegador. Diseño acordado con el usuario: primero el protocolo,
después la categoría filtrada por protocolo, y el System ID solo en mavlink. Capacidades declaradas, tipos de
vehículo y enlace por device fueron a `TODO.md`.

- Los protocolos siguen siendo **4** (ros, mqtt, robofleet, mavlink), cada uno con su gateway y su software en el
  robot. Lo que se agregó es el **formato de mensaje** de una categoría (`categoryModel.messageFormatOf`, deducido de
  sus `messageType`): `mavlink` (solo lo transporta el protocolo mavlink) o `ros_msg` (lo transportan ros, mqtt y
  robofleet). El filtro ofrece las categorías cuyo formato transporta el protocolo elegido.
- `categoryModel.deviceProblem` se valida en `POST` y `PUT /api/devices`, en el controller porque los schemas no
  importan models. El `PUT` se valida sobre **el device resultante** (lo guardado + el parcial): cambiar solo el
  protocolo a mavlink sin sysid también se rechaza.
- La categoría del formulario se remonta por familia (`key`): `SelectField` conserva la lista vieja hasta que llega la
  nueva y si no autoseleccionaría una categoría de la familia anterior.
- **Verificado contra un `server.js` real** (puerto 4001, DB en memoria): filtro, rechazos y alta correcta, con
  telemetría del PX4 SITL en el device recién creado.

## Riesgos abiertos

- **R1 · Altitud AMSL vs elipsoidal.** Desactualizado en parte (2026-10-25): `calculateLocalOrigin` hoy suma `0`
  (`sumAlt += 0`): `origin.alt` es 0 y la altura de una misión es RELATIVA al despegue, no AMSL. El encoder MAVLink
  manda `MAV_FRAME_GLOBAL_RELATIVE_ALT` salvo que la tarea diga `altitude_ref: amsl` (`vehicle-platforms.md` › F4/F5
  VTOL). Lo que sigue vale para ese caso y para la telemetría: `sensor_msgs/NavSatFix.altitude` (DJI, mavros) suele
  ser altura **elipsoidal WGS84**, y la ondulación del geoide en España ronda los +50 m, mientras que
  `GLOBAL_POSITION_INT.alt` es AMSL. Una misión `amsl` que mezcla los dos tipos promedia referencias distintas y cada
  drone vuela ~25–50 m fuera de lo planeado. Mitigación a decidir: normalizar todas las altitudes a AMSL en los
  decoders, con un param `altitude_ref: ellipsoid` por categoría y un modelo de geoide (EGM96), o como mínimo advertir
  cuando una misión mezcla referencias. No se puede medir en SITL (ver Resultados F0).
- **R2 · Ancho de banda SiK.** Un upload de misión larga más la telemetría a rates altos satura
  la radio, y el protocolo de misión empieza a hacer timeouts. Mitigación: rates bajos por
  categoría, y timeouts de item más largos para enlaces serie.
- **R3 · SiK multipunto.** Varias radios en la misma red y canal comparten el aire. Con
  firmware multipoint, o una radio por drone en canales distintos, el modelo "un enlace por
  puerto" aguanta. Sysids únicos son obligatorios.
- **R5 · `serialport` nativo.** Verificar que el `Dockerfile` del server instale los prebuilds
  (o tenga toolchain) para la arquitectura de despliegue.
- **R6 · Licencia LGPL** de `node-mavlink`. Sin problema como dependencia npm del server; tenerlo
  presente si se redistribuye cerrado.

(R4, un PX4 dado de alta a la vez por ROS 2 y por MAVLink, no se soporta y quedó documentado en `server/CLAUDE.md` ›
MAVLink Protocol.)

## Fuera de alcance (v1)

- Video: va por `device.camera` (RTSP/WebRTC) y no depende del protocolo.
- Descarga de archivos (MAVLink FTP, `camera_file_*`, `sync_files`).
- MAVLink signing.
- ArduPilot Plane/Rover: solo Copter.
- Parámetros (`PARAM_*`) desde la UI.
