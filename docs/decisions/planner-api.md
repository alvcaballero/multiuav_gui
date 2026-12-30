# API de planificadores

Estado: **CERRADO 2026-12-11** (fases 1 a 4). Cómo funciona hoy: `server/CLAUDE.md` › Mission planners. Lo que falta
(callback y cancelación, protocolo `v1`, lo que le falta al `builtin`): `TODO.md`.

## Por qué

El GCS hablaba con UN planificador, Smart-Flies, cableado: `PLANNING_HOST` (una URL), endpoints fijos
(`/mission_request` + `/get_plan`), polling de 10 s con timeout de 120 s y la respuesta con la forma de
Smart-Flies (`route[]` + `attributes`). Consecuencias:

- No se podía tener más de un planificador ni elegir cuál planea una misión.
- Smart-Flies emitía las mismas claves para todos los drones y el validador rechaza las que el perfil de la
  interfaz no admite.
- El filtro de qué drones pueden volar una misión vivía solo en el TIPO de misión, pero lo que realmente varía es
  qué sabe volar cada planificador.
- Código muerto: el flag `planningServer`, `planningModel.localPlanning()` y el branch `isPlanning` de
  `requestMission`. Y un rechazo no manejado cuando el planner no respondía.

## Decisiones

1. **Compatibilidad por tipo de aeronave y capacidades**, las dos dimensiones que ya usa el tipo de misión
   (`vehicleTypes` + `capabilities`, catálogo de `vehicle-platforms.md`). Nada de listas de categorías.
2. **Registro por archivo** (`config/planning/planners.yaml`), con N planificadores. Al arrancar el server comprueba
   cada uno y habilita solo los que responden; un planner caído no tumba el server y se reintenta cada 30 s.
3. **Un planificador simple dentro del GCS (`builtin`, vecino más cercano)**, no un proceso aparte: así no le roba
   cálculo al GCS más allá de milisegundos, y es el que planea cuando no hay externo. Habla el mismo contrato que
   los demás. Si algún día se le agrega algo pesado (2-opt…) se mueve a un `worker_thread`, sin sacarlo del GCS.
   - Cambio respecto al diseño: **va declarado en `planners.yaml`** (`protocol: builtin`, sin `url` ni `manifest`)
     en vez de existir siempre. Así se ve en `GET /api/planners`, se puede quitar y no es un caso especial en la
     selección. Su manifiesto es `BUILTIN_MANIFEST`, fijo en código: el archivo no puede declararlo.
4. **Smart-Flies se registra sin cambios de protocolo** (adaptador); solo cambia lo que emite por dron.
5. **Un planner pedido explícitamente y caído (o que no planea ese tipo) es un error**, nunca un cambio silencioso a
   otro: cambiar de planner cambia la calidad del plan.
6. **El planner solo recibe la foto del request** (no consulta al GCS mientras calcula): reproducible.
7. **`headers:` reservado** por planner (token, etc.), sin uso por ahora.
8. **El manifiesto declara por `case`**, con `targetTypes` opcionales. El `case` es el contrato semántico con el
   planner (el `id` de `planning/config.yaml` es del GCS). Hace falta `targetTypes` porque un mismo `case` cubre
   tipos de misión con objetivos distintos: el `case: 1` es torre (`object`) y vegetación (`point`). Un tipo de
   misión es planeable si su `case` está listado y su `type` en `targetTypes` (o falta, o es `any`).
9. **Doble filtro de dispositivos**: un dron es candidato solo si cumple lo que pide el tipo de misión Y lo que pide
   el planner para ese tipo (`requirementMismatch`, aplicada dos veces; el motivo dice quién lo exigió). Un `case`
   solo puede ESTRECHAR los `vehicleTypes` del planner; las capacidades se suman.
10. **Contrato del `missionProfile`**: cada dron del request lleva las claves de `params`, `actions` y
    `waypointParams` que su interfaz y su modelo admiten; un plan solo puede usar esas claves y valores que el
    perfil ofrece. El validador del GCS sigue estricto: no sanea nada, falla la misión con el motivo.

## Hallazgos al implementar

- **Arreglar las claves no bastaba.** Smart-Flies manda siempre `mode_yaw: 2` (RC) y `px4_mavlink` /
  `ardupilot_mavlink` solo ofrecen `[0, 3]`. Se encontró pasando la salida de Smart-Flies por `missionValidator`
  con el perfil real de cada interfaz (sin el perfil fallaban MAVLink, `v1` y `px4_ros2` sin gimbal). Solución en
  Smart-Flies: `UAV.fit_Option` reemplaza un valor de select no ofrecido por el default del perfil y lo avisa en
  `warnings`; los números nunca se tocan.
- La compatibilidad vieja de Smart-Flies era `compatible_cases` por modelo, no cámara/gimbal/VTOL. Su manifiesto
  ahora exige `camera` y `gimbal` y solo multirotor: un x500 con cámara pero sin gimbal, y un VTOL, ya no reciben
  misiones de Smart-Flies. Que "cámara, gimbal o VTOL" sea AND u OR nunca se decidió; se cambia en `planners.yaml`.
- El tipo de misión se buscaba por posición en el array y no por `id` (`getParam` sí lo hacía por `id`).
- Vegetación (id 3) pasó a ir al `builtin`: Smart-Flies solo toma `object` en el `case 1`.
- Un plan fallido de Smart-Flies (`Planner failed: …`, escrito como string) falla la misión al instante en vez de
  agotar el timeout.

## Fases (todas con tests; no se voló nada con ellas)

1. `planners.yaml` + registro + chequeo al arrancar + adaptador Smart-Flies; borrados `planningServer`,
   `localPlanning`, `isPlanning`, `PlanningRequest`/`fetchPlanning`. `PLANNING_HOST` / `PLANNING_SERVER` ya no se
   leen (aviso al arrancar si están).
2. Doble filtro y `missionProfile` por dron; Smart-Flies escribe solo esas claves. El manifiesto se valida al
   arrancar: un nombre inexistente deshabilita el planner con el motivo.
3. `GET /api/planners`, `planner` opcional en `POST /api/missions/requests`, id guardado en
   `Mission.request.planner` (no se le manda al planner). Rechazos corregibles como error HTTP con `code`
   (400/422/503); los de siempre (sin dispositivos, request inválido) siguen en 200.
4. `builtin`: vegetación y el tipo nuevo «sobrevuelo» (id 4, `case: 4`). Se apartó del diseño en: una tarea por dron
   (despegue, subida, objetivos; el fin lo da `mode_landing`) en vez de tres encadenadas, que solo agregaban cargas
   al mismo dron; sin avisos de autonomía (el perfil físico no trae una autonomía honesta); `planRunner` hace un
   primer `poll` inmediato para no esperar un periodo con un plan ya hecho; y el tipo 4 es `type: object` porque el
   mapa elige un punto por objetivo, así que hoy no se sobrevuela una línea o un área desde la UI.

## Mejoras del builtin (2026-12-31)

Reemplazan tres cosas de la fase 4: sin 2-opt, sin aviso de autonomía y solo un punto por objetivo. Nada de esto se
voló. **Sigue sin evitar colisiones**, ni entre drones ni con obstáculos.

1. **2-opt por dron, después del reparto voraz** (`builtin/twoOpt.js`). Mide el recorrido cerrado (con la vuelta a la
   base, que siempre se vuela). Los bloques quedan enteros; a lo sumo se recorren al revés. No mueve bloques de un dron
   a otro. Tope: 50 vueltas.
2. **Sigue dentro del proceso, sin `worker_thread`** (decisión 3). Medido con 500 objetivos: 0,2 s en el peor caso
   (posiciones al azar, un dron); un área de 500 vértices, 0,13 s. Con `Math.hypot` tardaba el triple.
3. **Aviso de autonomía, no rechazo**: `taskEnergyBudget` de `flightBudget.js`, la misma cuenta del validador. Ahora sí
   hay un dato honesto (`battery.flight_time_min`); si el modelo no lo declara se usan 40 min y el aviso dice que es
   una suposición. El validador ya avisaba, pero solo con lectura de batería.
4. **Los avisos del planner llegan al operador** en `problems` de `POST /missions/preview`. Antes iban solo al log. En
   un pedido directo («Plan and fly», ExtApp) siguen solo en el log.
5. **Líneas y áreas son tipos de misión aparte** (ids 5 y 6), con el mismo `case: 4`, y no un selector dentro del 4. El
   `type` del tipo de misión ya decide qué se elige en el mapa y qué planners sirven (`targetTypes`), y el id ya viaja
   por el pedido, su fila, el replan y los reportes. Un selector exigía un campo nuevo en todos esos lugares y la
   separación entre pasadas aparecería también al sobrevolar puntos.
6. **El pedido al planner lleva `targetType`** (el `type`): con un solo `case`, un planner no podía distinguir un
   contorno de una lista de puntos.
7. **Un área es un grupo de `locations` con sus vértices en orden.** No hay polígonos en el catálogo ni en el pedido; el
   cliente nunca repite el primer vértice y un sistema externo podría: se aceptan las dos formas.
8. **Barrido** (`builtin/areaSweep.js`): pasadas paralelas a uno de los lados del polígono, el que da menos tramos (menos
   giros); en uno convexo es a lo ancho de su lado más angosto. `pass_spacing` es la separación máxima. En uno cóncavo
   cada pasada se corta en tramos que quedan dentro y se barre por celdas; el salto recto entre tramos puede salir del
   contorno, y se avisa cuántos lo hacen (no se rodea). También se avisa si una esquina queda lejos de toda pasada.
9. **Un área la barre un solo dron**: dos en la misma área volarían pasadas vecinas y nada los separa. Para repartir, el
   operador dibuja dos áreas.
10. **Se rechaza, con el motivo**, un contorno que se cruza a sí mismo (no tiene un «adentro» claro), uno sin superficie
    y una separación que necesita más de `MAX_TARGETS` puntos.

## Protocolo `v1`: diseñado, SIN implementar

Para un planner externo nuevo que quiera describirse solo. Hoy solo existen los protocolos `smart-flies` y
`builtin`; el `v1` entra con el primer planner que lo hable. HTTP + JSON, asíncrono:

- `GET /v1/health` → `200 { status: "ok" }` (chequeo de arranque y reintento).
- `GET /v1/manifest` → `{ protocol, name, version, cases: [{ case, targetTypes?, capabilities?, vehicleTypes? }],
  requirements: { vehicleTypes, capabilities }, output: "tasks"|"route", limits: { maxDevices, maxTargets },
  callback }`. Con `protocol: v1` el manifiesto se pide al planner y uno escrito en el YAML se ignora.
- `POST /v1/plans` → `202 { id, status: "queued" }`. Request: `{ id, callbackUrl?, missionType, locations, meteo,
  settings, devices: [{ id, base, batteryLevel, vehicle, missionProfile }] }`. `id` es la PK de la misión y la
  clave de idempotencia. Errores síncronos `{ error: { code, message } }` (`400`, `409`, `422`).
- `GET /v1/plans/{id}` → `{ id, status: queued|running|done|failed|cancelled, progress?, warnings, plan?, error? }`;
  `error.code`: `INFEASIBLE`, `NO_DEVICES`, `INVALID_REQUEST`, `INTERNAL`.
- `DELETE /v1/plans/{id}` → `204`, idempotente: cancela mientras la misión está en `PLANNING`.
- Callback opcional (`callback: true` + `callbackUrl`): el planner hace `POST` con el cuerpo de `GET /v1/plans/{id}`;
  el polling queda como red de seguridad (cada 30 s).
- `plan`: el formato de misión del GCS (`tasks[]`; `route[]` si `output: route`). `initMission` no cambia.

## Sin decidir

- Si un planner externo puede registrar tipos de misión propios (con `settings`) en el catálogo.
- Si `builtin` puede regresar a otra base que la de salida (hoy `assignments` liga dron y base; se asume la misma).
