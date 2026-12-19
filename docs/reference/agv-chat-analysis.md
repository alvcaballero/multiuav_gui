# ANALYSIS — aprobación, feedback asíncrono y chat en el dashboard de RMF

Ola 2 (solo lectura). Autor: sesión `ind-gcs` · 2026-11-08 · rama `feat/eve-agent-integration` del GCS, sin tocar nada.
Rutas relativas a `/home/grvc/work/px4/llm_planner_gcs/multiuav_gcs` (GCS) salvo que diga otra cosa. `rmf-web` = `/home/grvc/work/Indra/rmf-web`.

**Cómo leer esto.** Todo lo marcado con `archivo:línea` lo leí en el código. Lo que no pude comprobar sin ejecutar nada está en
[§6 No verificado](#6-no-verificado). No arranqué el GCS, no hice builds, no toqué la DB.

---

## Resumen (para decidir)

| Tema | Hallazgo clave | Recomendación |
|---|---|---|
| 1. Aprobación | La puerta es **por nombre de tool**, estática (env) y **atada al input exacto**, no al estado. El humano ve nombre + todos los args + cuenta atrás. Sin respuesta en 5 min → falla cerrada. Solo dos decisiones (aprobar/denegar; denegar admite texto). | Dos tools separadas (`interrupt` vs `cancel`) con puerta estática, y el supervisor re-valida el dueño. Puerta condicional solo si hace falta. |
| 2. Feedback asíncrono | **No existe** vía para un evento externo hacia un chat raíz. `inject` solo sirve para chats hijo y no valida. | Endpoint nuevo `notify` (~50 líneas) que despierta al LLM + evento WS para la UI, **con guarda si hay aprobación pendiente**. Complementar con el error de la llamada bloqueante. |
| 3. Chat en rmf-web | El cliente del chat usa URLs relativas y `window.location.host`. Portarlo son ~4.400 líneas y 8–12 días. | Iframe como micro-app (0,5–1 día) para validar; widget mínimo (3–5 días) solo si el iframe se queda corto. No portar. |
| 4. Nombres | `rosNames.js` hace `/${device.name}${entry.name}`: el nombre del dispositivo **es** el namespace ROS. | Dar de alta `bcr_bot_1` y `bcr_bot_2` (no `agv_1`): así coincide con RMF y con el catálogo de `mcp_server`. |
| 5. allowedTools | Perfil sin `allowedTools` = **todas** las tools. Además el filtro solo decide qué se *ofrece* al LLM, no se re-comprueba al ejecutar. | Exigir `allowedTools` explícito; no tratarlo como frontera de seguridad: la defensa real va en `mcp_server`/supervisor. |

---

## 1. Aprobación hoy

### 1.1 Flujo completo (legacy; eve aparte en 1.6)

1. **Decisión de qué tool se gatea.** `requiresApproval(toolName)` = `TOOL_APPROVAL_REQUIRED.includes(toolName)` (`server/models/chat/legacy/toolApproval.js:90`).
   La lista sale de la variable de entorno `TOOL_APPROVAL_REQUIRED`, por defecto `load_mission_to_uav,start_mission` (`server/config/config.js:131`).
   `TOOL_APPROVAL_ENFORCE` es opt-out (por defecto activo, `config.js:142`).
2. **Aparcar el turno.** Cuando el LLM emite tool calls, `_parkForApproval` filtra las gateadas (`server/models/chat/legacy/chat.js:557`). Si hay alguna,
   **aparca todo el lote** (también las de solo lectura; comentario en `chat.js:515-517`). Por cada llamada gateada:
   - construye el input *resuelto* (args del LLM + `contextParams` del subagente; `chat.js:566-570`),
   - lo congela con `freezeToolCall` → `requestId`, `inputHash` sha256 del JSON canónico, `expiresAt` (`toolApproval.js:100-112`; canonización en `:62-85`),
   - lo persiste en `ChatToolApproval` (`toolApprovalStore.js:createPending`, `chat.js:571`) y deja traza en `ChatInputAudit` (`chat.js:572-583`),
   - emite `CHAT_TOOL_APPROVAL_REQUESTED` (`chat.js:586`).
   El turno **libera el lock del chat** (comentario `chat.js:546-548`; `server/CLAUDE.md:838`).
3. **Hacia la UI.** `OUTBOUND_MAP` convierte el evento en un mensaje WS `chatToolApproval {kind:'requested', requests}` y lo **difunde a todos los clientes**
   (`server/subscribers/websocketSubscriber.js:66-68`; no hay envío dirigido). Los eventos son `requested | resolved | failed` (`:66-74`).
   Tras recargar, el cliente reconstruye las pendientes con `GET /api/chat/approvals/:chatId` (`server/routes/chat.js:13`, `controllers/chat.js:100-111`;
   uso en `client/src/components/chat/useChatLogic.js:140`, `client/src/common/util/toolApproval.js:33`). Sobreviven a recarga y reinicio (`server/CLAUDE.md:839`).
4. **Respuesta.** El único camino es el mensaje WS entrante `chat:tool_approval_response` (`server/WebsocketInboundRouter.js:48-58`) →
   `chatController.respondToApproval` → `MessageOrchestrator.respondToApproval` (`chat.js:881`). Solo `optionId` `approve`|`deny`; cualquier otra cosa
   se marca `invalid_option` (`chat.js:886-888`). Texto libre en el chat no aprueba nada (`WebsocketInboundRouter.js:46-47`, `server/CLAUDE.md:825-827`). El archivo del handler está en `server/WebsocketInboundRouter.js`, no en `models/`.
   `ToolApprovalStore.resolve` es un `UPDATE … WHERE status='pending' AND expiresAt>now` atómico: la primera respuesta gana (`toolApprovalStore.js:98-115`).
5. **Reanudar y ejecutar.** `_resumeParkedTurn` (`chat.js:937`) **no vuelve a consultar al LLM**: ejecuta el input congelado
   (`chat.js:739`), `_denyUnapprovedToolCall` comprueba aprobado + hash idéntico + no caducado (`chat.js:778-818`, `toolApproval.js:123-143`) y reclama
   la ejecución una sola vez (`claimExecution`, `chat.js:797`). Si fue denegada, el LLM recibe un resultado `rejected` con
   `"<tool> was denied by the operator: <motivo>"` (`chat.js:784-789`).

### 1.2 ¿Qué ve el humano?

La tarjeta es `client/src/components/chat/ApprovalCard.jsx` (331 líneas). Muestra:
- Cabecera "Approval required" + etiqueta "Waiting · m:ss" (`:100-125`).
- **Nombre de la tool** en mono (`requestTitle`, `ApprovalCard.jsx:137`; quita el prefijo `servidor__` de eve, `client/src/common/util/inputRequest.js:26-34`).
- **Todos los args**, sin resumir, como filas clave/valor (`paramRows(request.action.input)`, `ApprovalCard.jsx:65`; `client/src/common/util/chatMessage.js:477-486`).
- Prefijo del hash (`:171-173`).
- Botones: **Approve & execute** / **Deny** (`LEGACY_APPROVAL_OPTIONS`, `toolApprovalStore.js:14-17`) y "Do this instead…", que es una denegación con texto
  (`ApprovalCard.jsx:30-33, 87`; ese texto llega al LLM como motivo, `chat.js:786-789`).

**No muestra**: estado del robot, tarea actual, qué se interrumpiría, ni el razonamiento del asistente. `toInputRequest` solo expone
`toolName`, `callId`, `input`, `inputHash`, `expiresAt`, `status` (`toolApprovalStore.js:23-38`).

### 1.3 ¿Se puede ligar a datos concretos (robot, task_id)?

- **A los args, sí y de forma fuerte.** Si `robot` y `task_id` son argumentos de la tool, el hash los cubre: aprobar `agv_cancel_task{task_id:X}` no autoriza `Y`
  (`toolApproval.js:123-143`, `server/CLAUDE.md:820-823`). Es verificable y está testeado (`server/test/test-tool-approval.js`).
- **Al estado, no.** El hash cubre solo el input. Nada re-consulta que "ese robot sigue teniendo esa tarea" ni que "el LLM sigue siendo el dueño"
  en el momento de ejecutar. Un robot cuyo control se revoca mientras hay una tarjeta abierta puede ser movido igualmente si el humano aprueba después.
  → La re-validación tiene que hacerla el supervisor (dueño/TTL), no el GCS.
- **Matiz sobre `CLIENTE_UNIFICADO.md` §4.5** ("la aprobación queda ligada al robot y la tarea concretos (verificado en `server/CLAUDE.md`)"): el
  `CLAUDE.md` dice "ligada al input serializado, nunca a la intención" (`:820`). Es cierto para robot/tarea **solo si van en los args**. Con el contrato actual
  (`rmf_task_api.md` §3) `agv_cancel_task` recibe solo `{task_id}`: la tarjeta mostraría un UUID sin decir de qué robot es.

### 1.4 ¿Qué pasa si nadie responde?

- TTL por defecto **300 000 ms** (`config.js:136`, `TOOL_APPROVAL_TTL_MS`), barrido cada **30 s** (`config.js:137`; `approvalSweeper.start()` en `server/server.js:165`).
- Al vencer, `sweepExpiredApprovals` marca `expired`, registra auditoría y **reanuda el turno con resultados rechazados** para no dejar un `function_call`
  sin respuesta en el historial (`chat.js:829-855`, `approvalSweeper.js:10-15`). El LLM ve el error `tool_approval_required`
  ("requires human approval before it can run"): al no estar `approved`, cae en la rama de `chat.js:791`, no en `ToolApprovalExpiredError`.
- La tarjeta pasa a "Expired … the assistant must request it again" (`ApprovalCard.jsx`, rama `expired`).
- Latencia real de expiración: hasta 5 min + 30 s. **Falla cerrada**: no se ejecuta nada.
- Parar el chat (Stop) cancela las pendientes (`_cleanupCancelledTurn`, `chat.js:246-262`).

### 1.5 ¿Por tool o condicional?

**Solo por nombre de tool, estática.** La lista se lee una vez al arrancar (`config.js:131`). No hay predicado sobre args ni sobre estado.
Un gate condicional ("solo si el robot tiene tarea RMF") exige tocar **dos** sitios que hoy llaman a `requiresApproval(name)`:
`_parkForApproval` (`chat.js:557`) y `_denyUnapprovedToolCall` (`chat.js:779`), y haría la decisión asíncrona (consultar el supervisor/RMF).

### 1.6 Eve

Con `engine:'eve'` la aprobación la gobierna eve: `respondToApproval` delega en `EveOrchestrator.respondToInput` (`controllers/chat.js:92-97`), las opciones
vienen en la request de eve (`approve`/`cancel`; `inputRequest.js:1-12`) y existe **una segunda lista** `FLIGHT_CRITICAL_TOOLS` en el repo de eve
(`server/CLAUDE.md:915-917`); `test-eve-flight-tools-contract.js` falla si el GCS gatea algo que eve no gatea. Los perfiles `allowedTools` **no aplican** a eve
(`controllers/chat.js:185-188`). `CLIENTE_UNIFICADO.md` ya fija el motor legacy, así que lo de abajo asume legacy.

### 1.7 Opciones y recomendación

| Opción | Qué es | Coste | Pros | Contras |
|---|---|---|---|---|
| **A. Lista estática ampliada** | Añadir tools al env `TOOL_APPROVAL_REQUIRED` (`config.js:131`) | 0 líneas de código; si eve, reflejar en `FLIGHT_CRITICAL_TOOLS` | Inmediato, ya probado | Pide aprobación **siempre** (robot libre o no); `agv_go_to_place` aprobaría cada movimiento |
| **B. Tools separadas por riesgo** (recomendada) | Una tool distinta para la acción que pisa a otro (p. ej. `agv_interrupt_task`/`agv_cancel_task`) con puerta estática; `agv_go_to_place`/`agv_transport_cart`/`agv_list_*` sin puerta | 1 tool nueva en `mcp_server` (hoy `interrupt/resume/kill` NO son tools del LLM, `rmf_task_api.md` §2.5) + env | Reutiliza todo; la decisión de 3 vías ("pausar / cancelar / nada") se expresa como aprobar una tool, denegar la otra, o denegar con "Do this instead…"; robot y task_id van en args → quedan en el hash | El LLM tiene que elegir la tool correcta; la tarjeta sigue sin mostrar el contexto salvo que el LLM lo pase como arg |
| **C. Gate condicional** | `requiresApproval(name, input)` asíncrono + `context` en la tarjeta | ~80–120 líneas servidor + ~30 cliente + tests (supuesto: consulta HTTP al supervisor ya existente) | Solo molesta cuando hay conflicto; la tarjeta puede decir "bcr_bot_2 tiene la tarea X" | Dos puntos de decisión con TOCTOU (el estado cambia entre aparcar y ejecutar); acopla el GCS al contrato del supervisor; migración de la tabla si se persiste `context` |
| **D. Aprobar en el dashboard/supervisor** | La tool devuelve `pending_approval` y el humano decide en la UI de RMF | Mayor: protocolo nuevo + polling | Un solo lugar de decisión | Se pierde el hash y la auditoría del GCS; el LLM debe sondear |

**Recomendación: B ahora, C solo si el uso real muestra demasiadas aprobaciones innecesarias.** Además, **ampliar la tarjeta con contexto** no es necesario si el supervisor
rechaza por su cuenta una orden de quien no es dueño: la puerta del GCS es la capa de *consentimiento humano*, no la de *autoridad*. Dejar la autoridad solo en el GCS
sería el error (§1.3: la aprobación no sabe si el dueño cambió).

---

## 2. Feedback asíncrono al chat

### 2.1 Qué existe

| Vía | Qué hace | ¿Lo ve el LLM? | ¿Despierta al LLM sin mensaje del usuario? | Evidencia |
|---|---|---|---|---|
| `POST /api/chat/subagents/:chatId/inject` | Añade un `subagent_result` al **chat padre** del `chatId` dado y lanza un turno | Sí (próximo y siguiente turno) | **Sí**: llama a `processMessage(parentChatId, …)` | `routes/chat.js:24`, `controllers/chat.js:301-320`, `subAgentManager.js:119-152` (`:145`) |
| WS saliente (`OUTBOUND_MAP`) | Difunde eventos del eventBus a la UI | **No**, solo la UI | No | `websocketSubscriber.js:36-74` |
| Mensaje `system_message` interno | Turno con directiva del orquestador | Sí | Sí, pero **no hay entrada externa** que lo dispare; solo se usa para reintentar errores del proveedor | `chat.js:474-492, 619-634` |
| `POST /api/chat/` o WS `chat:user_message` | Mensaje de usuario | Sí | Sí | `controllers/chat.js:27-58`, `WebsocketInboundRouter.js:21-45` |

**Detalles que importan:**
- **`inject` no sirve para un chat raíz.** `getSubAgentInfo` resuelve `parentChatId` desde el registro en memoria o desde `metadata.parentChatId` (`subAgentManager.js:17-39`).
  Para un chat normal ese campo no existe, no hay validación y se llamaría `processMessage(undefined, …)` (`:145`). Solo funciona si el chat del AGV se creó como subagente.
  Además toca el registro (`updateSubAgentStatus(chatId,'done')`, `:138`) y borra la sesión del proveedor (`chat.js:332-334`).
- **`inject` es solo legacy**: llama directamente a `MessageOrchestrator`, sin resolver motor (`subAgentManager.js:145`).
- **`system_message` se oculta en la UI** (`system_directive` se descarta del transcript, `client/src/common/util/chatMessage.js:30-31, 363-376`): el LLM lo recibe, el operario no lo ve.
  `subagent_result` sí se renderiza (`ChatMessages.jsx:276, 361`).
- **El WS saliente no pasa a la conversación**: añadir una entrada al mapa (patrón `:66-74`, ~15 líneas) avisa a la UI pero no entra en el historial del LLM.
- **Enviar como mensaje de usuario** (p. ej. un servicio que haga `POST /api/chat/`) lo muestra como burbuja del usuario y es indistinguible de lo que escribe una persona. No lo recomiendo.
- **Choque con una aprobación pendiente (inferencia, no probada):** el turno aparcado libera el lock, así que un `processMessage` externo entra enseguida, y el historial tiene un
  `function_call` sin `function_call_output`, que "los proveedores rechazan en la SIGUIENTE petición" (`approvalSweeper.js:10-15`, `server/CLAUDE.md:831-833`).
  Una notificación que despierte al LLM mientras hay una tarjeta abierta puede romper el chat. Necesita una guarda (`ToolApprovalStore.listPending(chatId).length > 0`).
- **El resultado de la llamada bloqueante ya es un canal.** `CLIENTE_UNIFICADO.md:149` exige que la revocación cancele el goal de Nav2 para que
  `move_to_world_pose_agv` (espera hasta 120 s) termine con error. Ese error sí vuelve al LLM dentro de su propio turno, sin ninguna infraestructura nueva.
  Lo que **no** cubre: LLM inactivo (sin llamada en curso) o una tarea RMF terminada.

### 2.2 Opciones

| Opción | Qué hay que construir | Coste | LLM lo ve | Despierta | Riesgo |
|---|---|---|---|---|---|
| **A. Solo error de la llamada en curso** | Nada en el GCS; supervisor cancela el goal y el resultado trae `control_revoked` | 0 | Sí, si hay llamada en curso | n/a | No cubre LLM inactivo ni "tarea completada" |
| **B. Pull** | Instrucción en `agv.md` + `agv_list_tasks`/estado antes de actuar | ~10 líneas de prompt | Cuando actúa | No | El LLM puede no mirar; consume tokens |
| **C. `notify` nuevo (recomendada)** | `POST /api/chat/chats/:chatId/notify {kind, text, data}` → `processMessage(chatId, {kind:'subagent_result'…})` o un kind nuevo visible; guarda de aprobación pendiente; evento WS para la UI | ~50–70 líneas servidor + 1 test (copia el patrón de `test-chat-*`); sin cambios de cliente si reutiliza `subagent_result` | Sí, persistido y mostrado | **Sí** | Gasta un turno de LLM por evento (puede llamar tools); hay que deduplicar eventos y acotar su frecuencia; solo legacy |
| **D. Solo UI** | Entrada nueva en `OUTBOUND_MAP` + render en cliente | ~15 líneas servidor + ~40 cliente | **No** | No | El LLM seguiría creyendo que controla el robot |
| **E. `inject` tal cual** | Crear el chat AGV como subagente | Cambia el modelo de chat | Sí | Sí | Sin guarda; acopla el chat de usuario a un padre ficticio |

**Recomendación: A + C.** A cubre el caso peligroso (el LLM está moviendo y le quitan el control) sin código. C cubre eventos asíncronos reales ("tarea RMF completada",
"control revocado mientras no hacía nada"), pero con tres reglas: (1) guarda contra aprobación pendiente (diferir o solo-UI), (2) cada evento lleva `eventId` para deduplicar,
(3) el supervisor es la fuente de verdad: el aviso es informativo, la orden del LLM se rechaza igual en el supervisor aunque el aviso no llegue.

---

## 3. Chat en el dashboard de RMF

### 3.1 Qué es el chat del GCS (medido)

| Pieza | Líneas | Notas |
|---|---|---|
| `client/src/components/chat/*` (15 archivos) | 3 341 | `useChatLogic.js` 705, `ChatMessages.jsx` 372, `ApprovalCard.jsx` 331, `ChatInput.jsx` 288, `ChatPanel.jsx` 260, `ChatThread.jsx` 260 |
| `client/src/common/util/{chatMessage,inputRequest,toolApproval,chatHistory,sendChatMessage,cancelChatMessage}.js` | 678 | `chatMessage.js` es lógica pura, sin React (cabecera, `:1-5`) |
| `client/src/store/chat.js` (Redux Toolkit) | 357 | 10 selectores `state.chat.*` + 4 `state.session.server` (`eveEnabled`, `eveDefaultAgent`, `llmProvider`, `llmModel`; `useChatLogic.js:34-51`) |
| **Total** | **≈ 4 376** | |

**Acoplamientos que dificultan un port:**
- URLs **relativas** en todo el cliente: `fetch('/api/chat/...')` (`useChatLogic.js:100,115,162,266,476,512,626`, `toolApproval.js:34`, `cancelChatMessage.js:2`) y el WS se abre contra
  `window.location.host/api/socket` (`client/src/SocketController.jsx:43-44`). El socket se comparte por `window.websocket` (`SocketController.jsx:52`, `sendChatMessage.js:3`, `toolApproval.js:13`).
- `SocketController` (que despacha `chatToolApproval`, `chatBusy`, etc., `:111-131`) vive en `App.jsx` y trae **toda la telemetría** (posiciones, dispositivos) al cliente.
- Dependencias: `react 19.2` (`ChatPanel.jsx:127` usa `<ChatNavigationContext value=…>`, sintaxis de React 19; en 18 es `.Provider`), `@mui/material ^9`,
  `@mui/icons-material ^9`, `@reduxjs/toolkit ^2.11`, `react-redux ^9`, `react-markdown ^10` + `remark-gfm`, `react-syntax-highlighter` (6 lenguajes), `react-rnd` (solo `ChatDrawer.jsx`).
- Tokens de tema propios (`warning.tint`, `warning.text`, `warning.icon`, `error.border`, `error.tint`, `error.text`; `ApprovalCard.jsx:33-38, 86-90`): en MUI 5 hay que ampliar la paleta.
- rmf-dashboard-framework: `react ^18.2`, `@mui/material ^5.8.3`, `@mui/icons-material ^5.8.3`, `rxjs ^7.5` (`rmf-web/packages/rmf-dashboard-framework/package.json:17-55`), **sin Redux**.
- La ruta `/chat` ya existe y renderiza solo `ChatPanel` a pantalla completa (`client/src/Navigation.jsx:77`, `pages/ChatPage.jsx`), pero cuelga de `<App>` (SocketController + `GET /api/geofences`).

### 3.2 Seguridad, CORS, WS (verificado en código)

- El GCS **no tiene autenticación** (ni en REST ni en WS; `controllers/chat.js:85-90` lo dice del socket). `responderPrincipalId` lo manda el cliente y se guarda como pista de auditoría.
  Cualquier cliente WS puede aprobar. Con el dashboard (JWT de RMF) en el mismo sitio, esto es una asimetría a decidir; no la resuelve ninguna de las opciones.
- CORS: `corsMiddleware` deja pasar **todo origen cuando `CORS_ENABLE` no es `'true'`** (`config.js:12`, `middlewares/cors.js:19-21`). Si se pone a `true`, solo `localhost:3000/4000/5052` y subredes
  `10.42.0.*`/`192.168.1.*` (`cors.js:4-13`), y **rechaza peticiones sin `Origin`** (`:25`). El dashboard (`:5173`) no está en la lista.
- WS: `new WebSocketServer({path, server})` sin `verifyClient` (`WebsocketManager.js:15`): no comprueba origen.
- Cabeceras de frame: no encontré `X-Frame-Options`, `frame-ancestors`, `helmet` ni CSP en `server/` (búsqueda en todo el árbol sin `node_modules`). Un iframe no está bloqueado desde el GCS.
- rmf-web: api-server con CORS `*` (`rmf-web/packages/api-server/api_server/app.py:163-165`); `StubAuthenticator` en el demo (según `CLIENTE_UNIFICADO.md` riesgo 5; no lo volví a leer).
- **Hueco que afecta al iframe:** el servidor de producción solo sirve estáticos (`server.js:97`, `express.static`) y **no tiene fallback SPA** (no hay `sendFile(index.html)` ni comodín;
  búsqueda en `server/`). `GET :4000/chat` en un build daría 404. Con Vite (`:3000/chat`) sí funciona (el proxy de `/api` y `/api/socket` está en `client/vite.config.*`).

### 3.3 Opciones

| | **I. Iframe como micro-app** | **II. Widget mínimo propio (React 18 / MUI 5)** | **III. Portar la UI (opción A de `CLIENTE_UNIFICADO.md`)** |
|---|---|---|---|
| Qué es | `createMicroApp('gcs.chat','Chat',()=>import('./chat-frame'),()=>({}))` (`rmf-dashboard-framework/src/components/micro-app.tsx`; ejemplo en `docs/micro-apps.md`) que pinta un `<iframe src="{GCS}/chat">` y se registra en `appRegistry`/`tabs` (`examples/demo/main.tsx:31, 82-105`) | Componente propio que habla con `/api/chat/*` + WS `/api/socket`; reutiliza copiando las utilidades puras | Copiar y adaptar los 15 componentes + store |
| Qué arrastra | Nada de React/MUI: el iframe trae su propio bundle (React 19/MUI 9/Redux) | `chatMessage.js` (486), `inputRequest.js` (71), `toolApproval.js` (38) por copia; UI nueva: lista de mensajes, input, tarjeta de aprobación, Stop, selector de chat; estado con `useReducer`/rxjs | Todo: MUI 9→5 (4 mayores), React 19→18, RTK/react-redux, react-markdown 10, syntax highlighter; ampliar paleta de MUI 5 |
| Auth / CORS / WS | Sin CORS (peticiones relativas dentro del origen del GCS). WS propio dentro del iframe. Cuidado: contenido mixto si el dashboard va en https y el GCS en http | **Cross-origin real**: base URL configurable (hoy no existe); `CORS_ENABLE` apagado o añadir `:5173` a la lista; WS sin comprobación de origen. Un WS más junto al de RMF (`:8000`) | Igual que II (base URL + CORS) y además dos WS |
| Líneas nuevas/modificadas | Rmf-web: ~40 (micro-app + componente + registro). GCS: ~5 (fallback SPA) si se usa el build; 0 con Vite | ~800–1 200 líneas nuevas (supuesto: sin historial paginado, sin subagentes, sin STT/imágenes, markdown básico) | ~4 400 líneas tocadas, de las que ~1 000 cambian de verdad (`value=`→`.Provider`, tokens, iconos, `sx`, store) |
| Esfuerzo | **0,5–1 día** (incluye probar aprobación y reconexión) | **3–5 días** (supuesto: 1 persona que conoce ambos repos; sin rediseño) | **8–12 días** (supuesto: 1 persona; 0,5 d tema, 4 d port, 1 d store, 2 d visual/regresión, 0,5 d base URL/CORS, resto: deriva con el GCS) |
| Contrato `/api/chat/*` | Sin dependencia: es la propia UI del GCS | Depende de un contrato que `docs/plans/chat-protocol.md` marca "Propuesto, no aceptado" (según `CLIENTE_UNIFICADO.md` §2) | Mismo riesgo, mayor superficie |
| Integración con el dashboard | Solo `postMessage` (hay que añadir un listener en la página del GCS); el chat sigue con el tema del GCS | Total (robot seleccionado, avisos de revocación, tema) | Total |
| Mantenimiento | Una sola UI | Dos UIs de chat que divergen | Dos UIs de chat que divergen, con mucho más código |
| Riesgos | Doble SocketController con telemetría pesada dentro del iframe; tamaños/scroll en `react-grid-layout`; no verifiqué que el iframe funcione en un navegador | Rehacer lógica de aprobación (la parte que no se debe equivocar) | Que el port "funcione" pero diverja del GCS en el primer cambio de protocolo |

**Recomendación: I ahora (validar el flujo extremo a extremo con el perfil AGV), II solo si el iframe resulta insuficiente (p. ej. se necesita que el dashboard dispare o cierre aprobaciones), III no.**
La tarjeta de aprobación y la lógica de resolución de estados (`resolvedOutcome`, `inputRequest.js:49-69`) son el código más delicado; copiarlas a otra base mantiene dos
implementaciones de una puerta de seguridad. Si se llega a II, copiar `chatMessage.js`/`inputRequest.js`/`toolApproval.js` tal cual y no reescribirlos.
`CLIENTE_UNIFICADO.md` ya dice que B se reevalúa cuando el contrato del chat esté estable; el iframe hace barato esperar.

Lo que el iframe **no** resuelve y hay que decidir aparte: el menú de decisión del *operario* (cuando el operario pide el control de un robot que usa el LLM) pertenece al
dashboard, no al chat (`CLIENTE_UNIFICADO.md` §4.5). Con iframe, el aviso de revocación al chat sigue siendo vía §2.2-C.

---

## 4. Nombres de robot

- `rosNames.js` es una función pura: `buildDeviceName(name, entry) = "/" + name + entry.name` (`server/models/ros/rosNames.js:5-7`). El nombre se guarda **sin barra inicial** y cada
  `name` de la interfaz empieza por `/` (comentario `:3-4`). El único que lo llama es el facade `ros.js` (`ros.js:6, 169, 219, 256, 293, 310, 476, 511, 523`).
- La interfaz `agv` (`server/config/devices/interfaces/agv.yaml`) declara: suscriptores `position` → `/odom` (`nav_msgs/msg/Odometry`) y `camera` →
  `/stereo_camera/right/image_raw/compressed`; acción `navigate_to_pose` → `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`). Firmware `nav2`, `vehicleTypes: [ugv]`, `defaultModel: bcr_bot`.
- Un dispositivo llamado **`bcr_bot_1`** da `/bcr_bot_1/odom`, `/bcr_bot_1/navigate_to_pose`, etc. Uno llamado **`agv_1`** daría `/agv_1/…` (los `agv_1` de `CLAUDE.md:701`
  y `rosNames.js:4` son solo ejemplos de redacción). **No hay campo alias**: `DeviceSchema` tiene `id, name, category, deviceModel, protocol, attributes, camera, files, lastUpdate, status`
  (`server/schemas/zod/devices.js:133-145`).
- **Alta de un AGV**: `POST /api/devices` (`routes/devices.js:9`, `controllers/devices.js:75-93`) o desde Settings → Devices en la UI. Mínimo `{name, category:'agv'}`;
  `protocol` toma `'ros'` por defecto y `deviceModel` el `defaultModel` de la interfaz (`bcr_bot`, `devices.js:84`; modelo en `config/devices/device_models/bcr_bot.yaml`: "ROS 2 ground robot driven by Nav2 (bcr_bot_1, bcr_bot_2)").
  Los dispositivos viven en la DB, no en archivos (`multiuav_gcs/CLAUDE.md`).
- **El nombre debe coincidir en tres sitios**: (1) namespace ROS en la simulación, (2) `deviceName` que usan las tools de GCS (`agvCommand.ts`, p. ej. `/${deviceName}/odom`), y
  (3) `robot` de las tools `agv_*` de RMF, que se valida contra el catálogo `robots[].name` (`mcp_server/src/tools/rmfTasks.ts:52-55`) y `destinos.md` §1 (`bcr_bot_1`, `bcr_bot_2`).
  **Recomendación: registrar `bcr_bot_1` y `bcr_bot_2`.** Con `agv_1/2` habría que mantener una tabla de equivalencias que hoy no existe en ninguna capa.
- `agv.md` habla de "AGV_1/AGV_2/AGV_3" en prosa y ejemplos (`agents/agv.md:121-127`), pero manda llamar `get_agv_fleet` para saber los nombres reales (`:66`); conviene
  actualizar los ejemplos para no inducir nombres inexistentes.

---

## 5. `allowedTools`: dónde se define y qué pasa sin él

- **Dónde.** Perfiles `server/models/chat/agents/*.md` con frontmatter. Los lee un parser manual (`agents/index.js:12-43`) que solo admite cadenas, `null` y listas planas con `  - item`;
  no admite listas en línea `[a, b]` ni anidados (`:9-11`). `loadAgent` hace `allowedTools: meta.allowedTools ?? null` (`:60`).
- **Qué perfiles se cargan.** Siete: `default, planner, defaultFast, plannerFast, agv, other, verification-mission` (`index.js:64-72`). `default2.md`, `planner_msgs.md` y `planner_msgs2.md` están en el
  directorio pero **no** en el mapa, así que no son seleccionables (esto matiza el riesgo 3 de `CLIENTE_UNIFICADO.md`, que los cita). La UI ofrece `default, defaultFast, agv` (`index.js:74-78`),
  pero `POST /api/chat/chats {agentProfile}` acepta **cualquier clave de `agents`** (`controllers/chat.js:190`), incluido `other`.
- **Cuándo se elige.** Al crear el chat (`setAgentForChat`, `index.js:119`; metadata `agentProfile`) y se resuelve en cada turno (`TurnContext.build`, `turnContext.js:60`).
  Un nombre desconocido cae al perfil `default` (`index.js:106-111`).
- **Sin `allowedTools` = todas las tools.** Clave ausente → `null` (`index.js:60`) → `getToolsForProvider` devuelve **todas** (`chat.js:1019-1021`). `other.md` lo declara explícitamente como
  `allowedTools: null` (`other.md:5`). `allowedTools:` sin elementos da `[]` → ninguna tool (`chat.js:1024-1027`). Una errata en el nombre de la clave (`allowedtools`) también da `null`: **falla abierta en silencio**.
- **No es una frontera de seguridad.** El filtro decide qué *se ofrece* al proveedor (`chat.js:1005-1031`; `openaiHandler.js:312-320`). Al ejecutar, `executeToolCalls` (`chat.js:723-770`)
  llama a `mcpClient.executeTool`, que solo comprueba que la tool exista (`mcpClient.js:240-241`); no vuelve a mirar `allowedTools`. Mitigación real: lista de denegación en `mcp_server`
  / el supervisor (ya prevista en `CLIENTE_UNIFICADO.md` riesgo 3) y la puerta de aprobación (que sí se aplica al ejecutar, `chat.js:779`).
- **Perfil `agv` hoy** (`agv.md:1-16`): `get_agv_fleet, move_to_world_pose_agv, move_relative_robot_frame, send_stop_agv, download_device_camera_image, get_agv_lidar, wait_seconds,
  get_free_position_near, pickup_object_agv, drop_object_agv`. **Ninguna `agv_*` de RMF** (`agv_list_destinations/go_to_place/transport_cart/cancel_task/list_tasks`) y **sí** las tres que
  mandan goals directos a Nav2 (`move_to_world_pose_agv`, `move_relative_robot_frame`, `pickup/drop`), que son las que el diseño quiere que pasen por el supervisor.
  Para el flujo RMF hay que decidir si se mantienen como ruta de operario o se retiran del perfil del LLM.
- **Eve** no usa estos perfiles (`controllers/chat.js:185-188`).

**Recomendación:** (1) `allowedTools` siempre explícito en perfiles que toquen AGV; (2) un test que falle si un perfil seleccionable no declara la clave (ver `test-llm-handlers.js` como patrón);
(3) quitar `other` de `agents` o declararle una lista; (4) no presentar el filtro como seguridad: la denegación va en `mcp_server`.

---

## 6. No verificado

- Nada se ejecutó: no arranqué el GCS ni rmf-web, no hay pruebas en navegador. Que el iframe cargue y la tarjeta funcione dentro de él es **inferencia** (sin `X-Frame-Options`, URLs relativas).
- El choque entre una notificación externa y una aprobación pendiente (§2.1) lo deduzco del comentario de diseño de `approvalSweeper.js`; no hay prueba que lo reproduzca.
- Qué dispositivos existen hoy en la DB del GCS (¿`agv_*` o `bcr_bot_*`?) no lo miré.
- Marco de coordenadas de `/odom` (ENU local del GCS) frente al mapa de RMF no lo investigué; afecta a `get_agv_fleet` y a cualquier cruce posición↔tarea.
- `get_agv_fleet` y el resto del perfil `agv` asumen nombres de dispositivo; no comprobé el comportamiento de `agv.md` con 2 robots frente a los 3 que describe.
- Estimaciones de §3.3 y §2.2 son mías, con los supuestos escritos en cada celda; no medí tiempos reales.
- La compatibilidad de iconos de `@mui/icons-material` 9 → 5 (nombres como `GppMaybeOutlined`, `PsychologyOutlined`) no la comprobé.
- La condición `allowedTools` como cadena (lista en línea mal escrita) haría que `includes` compare subcadenas: lo deduzco del código (`chat.js:1030`), no lo probé.

## 7. Siguiente paso sugerido (si el usuario valida)

1. Decidir §1.7 (B) y §2.2 (A + C) con el usuario.
2. Nada que tocar en el GCS hasta que exista el contrato `supervisor_api`; lo primero sería el perfil `agv` (lista de tools + ejemplos de nombres) y, si se elige I, el fallback SPA.
3. Pruebas a pedir cuando se implemente: aprobación de `agv_cancel_task` con args ligados; caducidad (TTL) sin respuesta; `notify` con aprobación abierta; `allowedTools` ausente.

---

## 8. Decisiones tomadas (2026-11-08)

Registradas por el usuario en `indra/docs/ROADMAP.md` §7 (D12–D14). Siguen mis recomendaciones de §1.7, §2.2 y §3.3.

| ID | Decisión | Detalle |
|---|---|---|
| **D12** | Tool separada `agv_interrupt_task` con puerta fija | Va en `TOOL_APPROVAL_REQUIRED` (§1.7, opción B). `agv_go_to_place` y `agv_transport_cart` quedan sin puerta. El supervisor re-valida el dueño por su cuenta (§1.3): la puerta del GCS es consentimiento humano, no autoridad. La tool la crea `ind-mcp`; si eve la usa, hay que reflejarla en `FLIGHT_CRITICAL_TOOLS`. |
| **D13** | Error de la llamada en curso + endpoint `notify` | El supervisor cancela el goal y la llamada bloqueante devuelve el error (§2.2-A). Para eventos con el LLM inactivo, `notify` nuevo con guarda de aprobación pendiente y `eventId` para deduplicar (§2.2-C). |
| **D14** | Chat en RMF como iframe de micro-app + fallback SPA en el GCS | Micro-app en `rmf-dashboard-framework` (lo hace `ind-web`). En el GCS, fallback SPA para que `/chat` no dé 404 en el build (§3.2-3.3). |

### Lo que me toca implementar en el GCS (ROADMAP §10.3, puntos 2 y 3)

Estado: **en espera**. No se edita `multiuav_gcs` hasta recibir el encargo de ind-orq. Rama `feat/eve-agent-integration`, sin ramas nuevas, sin push, sin commits.

**Punto 2 — cerrar E7 (parte `ind-gcs`):**
1. Perfil `agv` (`server/models/chat/agents/agv.md`) con `allowedTools` explícito: tools `agv_*` de RMF, **sin** las de movimiento directo (`move_to_world_pose_agv`, `move_relative_robot_frame`, `pickup_object_agv`, `drop_object_agv`; revisar `send_stop_agv`). Actualizar los ejemplos que nombran `AGV_1/2/3` (§4).
2. Dispositivos `bcr_bot_1` y `bcr_bot_2` (categoría `agv`, modelo `bcr_bot`), de modo que el nombre coincida con RMF y con el catálogo de `mcp_server` (§4).
3. Test que falle si un perfil seleccionable (clave de `agents` en `agents/index.js`) no declara `allowedTools` (§5). Hay que decidir qué hacer con `other` (`allowedTools: null`, seleccionable por API).

**Punto 3 — E3/E4/E8 (parte `ind-gcs`):**
4. Endpoint `notify` (p. ej. `POST /api/chat/chats/:chatId/notify`): despierta al LLM, persiste el aviso visible en la UI, **difiere o solo-UI si hay aprobación pendiente** (`ToolApprovalStore.listPending`), deduplica por `eventId`, solo legacy. **Depende de `supervisor_api.md`** (contrato que escribe ind-orq) para el formato del evento.
5. Fallback SPA de `/chat` en `server/server.js` (hoy solo `express.static`, línea 97).
6. Añadir `agv_interrupt_task` a `TOOL_APPROVAL_REQUIRED` (env, por defecto en `config.js:131`) cuando `ind-mcp` publique la tool.

**No me toca:** `agv_interrupt_task` y tools del supervisor (`ind-mcp`), micro-app del iframe (`ind-web`), `rosbridge` (`ind-indra`).

**Pruebas previstas:** aprobación de `agv_interrupt_task` con args ligados; caducidad sin respuesta; `notify` con aprobación abierta; perfil sin `allowedTools`; `/chat` servido por el build.

### Decisión sobre el perfil `other` (ind-orq, 2026-11-08)

**Decidido:** `other` NO se elimina (puede tener usos UAV no conocidos). En el punto 2 recibe `allowedTools` **explícito** = las tools que hoy recibe (todas, por `null`) **menos**:
- movimiento directo de AGV: `move_to_world_pose_agv`, `move_relative_robot_frame`, `cancel_agv_action`, `send_stop_agv`, `pickup_object_agv`, `drop_object_agv`;
- ROS crudo: `pub_ros_topic`, `ros_service_call`.

El test "todo perfil seleccionable declara `allowedTools`" lo cubre. Nota de implementación: la lista se calcula contra las tools registradas en `mcp_server` en el momento de implementar (hoy `null` = todas, así que hay que enumerarlas), y cualquier tool nueva quedará fuera hasta añadirla a mano.
