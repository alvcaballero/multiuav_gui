# Plan: MQTT como tercer protocolo de la GCS (CERRADO 2026-10-26)

Estado: **lado GCS terminado** (`server/models/mqtt/`; el contrato de topics, el sobre de los servicios y el
servidor están en `server/CLAUDE.md` › MQTT Protocol y en `server/models/mqtt/mqttTopics.js`). Lo que queda es del
dron (fork de `mqtt_client`, broker/ACL, SITL) y está en `TODO.md` › MQTT y `TODO.md` › `mqtt_client`. Este archivo
queda como registro de decisiones, del diseño del lado dron (no está documentado en ningún otro lado), del riesgo
técnico y de lo verificado. Fecha del plan: 2026-10-14.

## Objetivo

Recibir telemetría de los drones y comandar sus servicios ROS por MQTT, en paralelo a `ros` (rosbridge) y `robofleet` (FlatBuffers). El device elige su transporte con `protocol: 'mqtt'`.

## Decisiones tomadas

- Alcance: **PX4 / ROS 2 (Jazzy)**. ROS 1 (DJI Noetic) queda fuera; `mqtt_client` es solo ROS 2. Puede escalar a más robots.
- MQTT **convive** con rosbridge, no lo reemplaza.
- `mqtt_client` corre **a bordo de cada dron**. El **broker (mosquitto) corre en la máquina de la GCS**.
- Servicios: **fork de `ika-rwth-aachen/mqtt_client`** que suma un bridge de servicios ROS con `rclcpp::GenericClient`. Un solo nodo a bordo para telemetría y servicios. El plan de reserva `rclpy` **no hizo falta**: el spike salió bien (ver Riesgo técnico).
- El `id` de correlación va **en el payload JSON** con un topic de respuesta único, no en MQTT 5 Correlation Data ni en un topic por id (`.../response/<id>`). Una sola GCS lee las respuestas, así que la suscripción efímera por llamada no aporta nada y es más difícil de depurar con `mosquitto_sub`.
- Transitive Robotics: **descartado**. Corre sobre MQTTSync (otro modelo de datos) y trae runtime de sandboxes y JWT. Lo único que se toma es el patrón RPC genérico sobre MQTT (request con `id`, respuesta con `id`), que ya es el nuestro, con lo que su `call()` no hace: **timeout del lado cliente**.

## Contrato

Los topics (`muav/<device>/pub/<slot>`, `.../srv/<name>/{request,response}`, `.../status`), el sobre de los servicios
(`{id, ts, ttlMs, request, nan?}` → `{id, success, response, error}`; para un publish `{id, ts, ttlMs, message}` en
`muav/<device>/cmd/<key>`, ver Pieza 2b) y el mapeo con `devices_msg.yaml` los define
`server/models/mqtt/mqttTopics.js`: es la única fuente, y el fork del dron tiene que coincidir con ella. La
telemetría es JSON con la misma forma que entrega rosbridge, así `decodeMsg` se reutiliza tal cual.

## Arquitectura

```
 DRON (PX4/ROS2)                    GCS (Node.js + mosquitto)
 ┌─────────────────────┐            ┌──────────────────────┐
 │ mqtt_client (FORK)  │─ pub/slot ▶│ models/mqtt/         │
 │  ├ bridge de topics │            │   MqttServer.js      │
 │  │  (upstream)      │            │                      │
 │  └ bridge de        │◀ request ──│  decodeMsg →      │
 │    servicios (nuevo)│─ response ▶│  positionsController │
 │    GenericClient    │            │  pending[id]         │
 └─────────────────────┘            └──────────────────────┘
```

### Pieza 1: telemetría (parte upstream del nodo)

- Una instancia por dron. `bridge.ros2mqtt` con `json: true` + `ros_type` por topic.
- Mapeo `/<dev>/<topic ROS>` → `muav/<dev>/pub/<slot>`, tomado de `devices_msg.yaml`.
- Fijar `client.id` (sin él no se puede usar el buffer de cliente).
- Presencia: `mqtt_client` ya expone configuración de last will; se usa para `muav/<device>/status`.

### Pieza 2: bridge de servicios (el fork) — HECHO (commit `56e1e29` de `muav/service-bridge`)

Vive en el fork `arpoma16/mqtt_client`, rama `muav/service-bridge` (`MqttClient.hpp:487-518`, `MqttClient.cpp:1798-1943`,
ejemplo en `mqtt_client/config/params.srv.yaml`). Es una sección `bridge.srv`, con el patrón de configuración por
parámetros ROS de `bridge.ros2mqtt` / `bridge.mqtt2ros`; agregar un servicio es una entrada del YAML, sin recompilar:

```yaml
bridge:
  srv:
    services: [set_bool]
    set_bool:
      ros_service: /set_bool
      ros_type: std_srvs/srv/SetBool
      request_topic: muav/drone1/srv/set_bool/request     # explícitos, no se derivan
      response_topic: muav/drone1/srv/set_bool/response
      timeout: 5.0
      advanced: { mqtt: { qos: 1 } }
```

Cómo funciona (verificado leyendo el código, 2026-12-20):

1. El hilo MQTT encola el payload; un timer de 20 ms en el ejecutor ROS lo despacha (orden FIFO, sin tocar ROS desde
   el hilo de Paho).
2. Parsea el sobre `{id, ts, request}`; descarta uno malformado (sin `id` string). **Deduplica por `id`** (últimos 512
   por servicio): QoS 1 puede entregar dos veces y un `command_mission` no debe ejecutarse dos veces.
3. Servicio no disponible (`service_is_ready()`) → responde `service unavailable` de inmediato.
4. JSON → request con `rosidl_typesupport_introspection_cpp` sobre la struct en memoria (`RosMsgJson.cpp`, `jsonToMessage`),
   `GenericClient::async_send_request`, sin bloquear.
5. Respuesta o `timeout` → `{id, success, response, error}` en `response_topic` (`timeout`, `invalid request: …`,
   `invalid response: …`). Un `null` de un campo float/double lo convierte en NaN (`RosMsgJson.cpp:62-69`).

**Lo que todavía NO hace**: validar `ts`/`ttlMs` (un request viejo se ejecuta igual) ni leer `nan`. Está en `TODO.md`.

El fork trae además `max_rate` en `ros2mqtt` (`6486cf0`), `online_message` retenido en `last_will` (`e08d77e`: la
presencia `online`/`offline` de `muav/<device>/status`) y un arreglo de constantes de `px4_msgs` para `rosx_introspection`
(`cb43b6c`).

Notas:

- `devices_msg.yaml` usa tipos estilo ROS 1 (`std_srvs/SetBool`); en ROS 2 el tipo es `std_srvs/srv/SetBool`. La GCS (o el generador de config) normaliza.

### Pieza 2b: bridge de publishers (comandos que son un topic, no un servicio)

El comando de PX4 (`/fmu/in/vehicle_command`, `px4_msgs/msg/VehicleCommand`) es un **topic** que la GCS publica, no un
servicio: sin este puente un Gimbal, un Arm o un Takeoff por MQTT no sale de la GCS. El lado GCS está hecho; esto es lo
que el nodo del dron tiene que cumplir. `bridge.mqtt2ros` de upstream no sirve tal cual: pasa el payload crudo a
`rosx_introspection`, sin desempaquetar `message`, sin vencimiento y sin `nan`, y correría en el hilo de Paho.

- **Decisión**: una sección propia `bridge.cmd`, análoga a `bridge.srv` (no un modo `envelope:` dentro de `mqtt2ros`:
  cambiaría su semántica y complicaría rebasar contra upstream). Una entrada por clave: topic ROS, tipo ROS, topic MQTT,
  `default_ttl_ms` para cuando el sobre no trae `ttlMs`.
- Implementación sugerida: reusar `RosMsgJson` (`jsonToMessage`, que ya pasa `null` a NaN en float/double) y publicar
  con un publisher genérico; encolar como `srv_queue_` y despachar en el ejecutor ROS, para el orden FIFO.
- Topic `muav/<device>/cmd/<key>` (`<key>` = la clave del bloque `publishers` de la interfaz, `vehicle_command`), QoS 1.
  El dron se suscribe a cada `cmd/<key>` de su config y publica el `message` en el topic ROS asociado a esa clave.
- Sobre: `{ id, ts, ttlMs, message, nan? }`. **No hay respuesta**: un publish no se contesta; el resultado del comando
  llega por telemetría (`vehicle_command_ack`).
- **Descartar** si `now - ts > ttlMs` (5 s por defecto). El broker guarda un comando para un dron que no está y se lo
  entrega al volver: un Arm o un Takeoff atrasados no pueden ejecutarse. Pide relojes sincronizados (chrony/NTP); sin
  eso el descarte no es fiable, igual que el de los servicios (ver Seguridad en `TODO.md`).
- **`nan`**: lista de JSON Pointers (RFC 6901) de los campos de `message` que eran NaN y viajan como `null`
  (`["/param3", "/param4"]`). Después de parsear y antes de armar el mensaje ROS, el dron pone esos campos en NaN. JSON no
  tiene NaN y el literal desnudo lo rechaza nlohmann; un centinela dentro del valor chocaría con un valor real. PX4 lee NaN
  como "sin valor": las velocidades del gimbal van en NaN y un 0 no lo mueve. Como `jsonToMessage` ya pasa todo `null`
  de un float a NaN, la lista es la fuente de verdad: un `null` que no está en `nan` es un error de campo, y un puntero a un
  campo que no es float/double rechaza el mensaje.
- Los **servicios** llevan el mismo `nan` en su `request`, y también `ttlMs`: un request vencido se contesta
  `{success:false, error:"expired"}` (callar haría esperar a la GCS hasta su timeout de 8 s).
- Orden: una secuencia (Gimbal PX4 = CONFIGURE y luego PITCHYAW) llega en orden porque la GCS espera el ack del broker
  de cada publish antes del siguiente; el dron debe publicar en el orden en que llegan.
- No cubierto: el heartbeat de la GCS (`heartbeat:` de la interfaz, que PX4 pide para armar con `NAV_DLL_ACT > 0`) lo
  publica hoy solo el camino ROS; un dron por MQTT tendría que recibirlo por este mismo puente.

### Pieza 3: servidor

Hecha: `server/models/mqtt/MqttServer.js`, documentada en `server/CLAUDE.md` › MQTT Protocol. La decisión que la
distingue de robofleet: `sendCommand` espera la respuesta real del dron (o el timeout), no devuelve `success` al
enviar.

## Riesgo técnico principal: GenericClient ↔ JSON — RESUELTO

La duda era si el `void*` de `GenericClient` es CDR o la struct C++ en memoria. **Es la struct**: el fork la llena con
`rosidl_typesupport_introspection_cpp` (`init_function` → `jsonToMessage` → `async_send_request` → `fini_function`) y
convierte la respuesta con `messageToJson`, ambos en `RosMsgJson.cpp`. No usa `rosx_introspection` para los servicios, así
que la duda de la definición de `.srv` no aplica. Un `null` de un campo float/double pasa a NaN en esa conversión. El plan
de reserva `rclpy` queda descartado; el contrato y el servidor no cambiaron.

## Seguridad (obligatorio, no opcional)

Un request de `command_mission` arma un dron.

1. **Replay**: con QoS 1 y sesión persistente el broker puede entregar un comando viejo al reconectar. Mitigación principal: sesión **limpia** del dron (`clean_session=true`) y `retain=false`, así no hay cola de mensajes para un dron offline. Mitigación secundaria: descartar por `ts`.
2. **Reloj**: el descarte por `ts` compara el reloj de la GCS contra el del dron. Si el dron no tiene NTP/chrony, el TTL falla en un sentido o en otro. Requiere sincronía de relojes (o usar el *message expiry interval* de MQTT 5 en vez de `ts`).
3. **Escritura abierta**: sin auth/ACL cualquiera en el broker comanda drones. ACL en mosquitto: solo la GCS escribe en `srv/+/request`; cada dron solo escribe en `muav/<su device>/#`.
4. **Presencia**: LWT retained en `muav/<device>/status` para detectar un dron caído.
5. **Timeout en la GCS**: toda llamada tiene timeout propio y limpia su pendiente; nunca queda colgada.

## Lo que falta del lado dron (criterios de salida; el backlog está en `TODO.md`)

- **F3a y F3b: hechos** (Pieza 2). Falta probarlos de punta a punta contra la GCS (ver `TODO.md`).
- **Vencimiento y `nan` en el dron**: el bridge de servicios debe descartar por `ts`/`ttlMs` (respondiendo `expired`) y
  aplicar `nan`; el de publishers (Pieza 2b) no existe.
- **Sesión limpia, ACL/auth, LWT, reconexión, relojes**: un dron caído se detecta y el broker rechaza la escritura no
  autorizada.
- **PX4 SITL y luego dron real**: una misión cargada y ejecutada de punta a punta.

## Verificado vs. pendiente

Verificado:

- `mqtt_client` (ika-rwth-aachen) solo puentea topics; sus únicos servicios son `is_connected`, `new_ros2mqtt_bridge` y `new_mqtt2ros_bridge`. Ya usa `rosx_introspection` para JSON ↔ mensaje y `GetMessageDefinition(type)` (leído en el código local).
- `rclcpp` 28.1.22 (Jazzy) instalado trae `generic_client.hpp`; expone `async_send_request(const Request)` con `Request = void*` y `prune_requests_older_than`. El `void*` es la struct en memoria (el fork lo usa así).
- `mosquitto` y `paho-mqtt` **no** están instalados en esta máquina.
- No existe un bridge ROS 2 ↔ MQTT genérico con servicios y correlación (según una búsqueda por fetch, sin leer el código fuente de cada candidato). El issue #72 de `mqtt_client` sigue abierto.

Pendiente de probar:

- El puente de servicios del fork contra la GCS real (hoy: probado solo el lado GCS con un cliente falso).
- Conversión de respuestas con tipos anidados y arrays.
- Comportamiento de `mqtt_client` con QoS `best_effort` de los topics de `px4_msgs`.
- Sincronía de relojes dron ↔ GCS.

## Fuera de alcance (primera versión)

- Acciones ROS (la GCS las usa, p. ej. `camera_file_download`). Quedan para después; el mismo diseño del bridge de servicios podría extenderse.
- (Publishers GCS → dron: ya no está fuera de alcance, ver Pieza 2b.)
- Video / cámaras.
- Autodescubrimiento de servicios (Transitive publica su lista cada 2 min; acá se declara en YAML).
