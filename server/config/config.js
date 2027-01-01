import dotenv from 'dotenv';
import path from 'path';
import { fileURLToPath } from 'url';
import { logger } from '../common/logger.js';

dotenv.config();

const __dirname = path.dirname(fileURLToPath(import.meta.url));

export const env = process.env.NODE_ENV || 'dev';
export const port = Number(process.env.PORT) || 4000;
export const CorsEnable = process.env.CORS_ENABLE === 'true';
export const RosEnable =
  typeof process.env.ROS_CONNECTION === 'undefined' ? true : process.env.ROS_CONNECTION !== 'false';
export const FbEnable = typeof process.env.FB_CONNECTION === 'undefined' ? true : process.env.FB_CONNECTION !== 'false';
// MQTT is opt-in: it needs a broker (mosquitto) that most installs do not have.
export const MqttEnable = process.env.MQTT_CONNECTION === 'true';
export const MqttUrl = process.env.MQTT_URL || 'mqtt://127.0.0.1:1883';
// MAVLink is opt-in. MAVLINK_LINKS: comma-separated links, `udp:<bind host>:<port>` (listen,
// PX4/ArduPilot send to it) or `tcp:<host>:<port>` (connect). See docs/decisions/mavlink.md.
export const MavlinkEnable = process.env.MAVLINK_CONNECTION === 'true';
export const MavlinkLinks = process.env.MAVLINK_LINKS || 'udp:0.0.0.0:14550';
export const StreamServer = process.env.STREAM_SERVER === 'true'; //if use mediamtx server in local host
export const LocalGlyphs = process.env.LOCAL_GLYPHS === 'true'; // if local server have a glyphs server
export const NoElevation = process.env.NO_ELEVATION === 'true'; // no terrain elevation at all (offline): every elevation is unknown
// Whether the factory element types (server/config/element-types/, tracked by git) can be edited from the UI. Editing
// one writes into that folder, which is what a developer wants (the change shows up in git) and what a deployment must
// not allow. Default: on, except when NODE_ENV is `production`; `ELEMENT_TYPES_EDIT_BUILTIN` (true/false) decides either way.
export const ElementTypesEditBuiltin =
  process.env.ELEMENT_TYPES_EDIT_BUILTIN === undefined || process.env.ELEMENT_TYPES_EDIT_BUILTIN === ''
    ? env !== 'production'
    : process.env.ELEMENT_TYPES_EDIT_BUILTIN === 'true';
// Where the terrain elevation comes from (models/terrain/terrainProvider.js PROVIDERS): `opentopodata` | `none`
export const TerrainProvider = process.env.TERRAIN_PROVIDER || 'opentopodata';
// Another opentopodata (self-hosted, for no internet), with its dataset(s): http://localhost:5000/v1/eudem25m,mapzen.
// Unset: the public API (the default lives in models/terrain/providers/opentopodata.js)
export const TerrainUrl = process.env.TERRAIN_URL || undefined;
export const useExternalDb = process.env.DB === 'true';
export const dbType = process.env.DB_TYPE;
export const dbUser = process.env.DB_USER;
export const dbPassword = process.env.DB_PASSWORD;
export const dbHost = process.env.DB_HOST;
export const dbName = process.env.DB_NAME;
export const dbPort = process.env.DB_PORT;
// Local SQLite file (used when DB !== 'true'). Absolute by default: a bare
// 'data/sequelize.sqlite' resolves against the process cwd, and a script run from
// outside server/ would silently open a separate, empty database. The test script
// sets ':memory:' so tests never touch (or migrate) the real one.
export const dbStorage = process.env.DB_STORAGE || path.join(__dirname, '..', 'data', 'sequelize.sqlite');
// The planners the GCS can ask for a mission (relative to common/, like every readDataFile path).
export const PlannersFile = process.env.PLANNERS_FILE || '../config/planning/planners.yaml';
export const missionDataPath = process.env.MISSION_DATA_PATH ?? '../data/';
export const processThermalImg = process.env.PROCESS_THERMAL_IMG === 'true';
// Absolute path so the invocation does not depend on the process CWD.
// `uv run --project <dir>` resolves the pyproject.toml/.venv living next to the script.
const thermalProjectDir = path.resolve(__dirname, '../utils/proccessThermalImg');
const thermalScriptPath = path.join(thermalProjectDir, 'processThermalGen.py');
export const processThermalScript =
  process.env.PROCESS_THERMAL_IMG_SRC ?? `uv run --project "${thermalProjectDir}" "${thermalScriptPath}"`;
export const extApp = process.env.EXT_APP === 'true';
export const extAppUrl = process.env.EXT_APP_URL || '';
export const extAppUser = process.env.EXT_APP_USER || '';
export const extAppPWD = process.env.EXT_APP_PWD || '';
export const LLM = process.env.LLM === 'true';
export const LLMProvider = process.env.LLM_PROVIDER || 'openai';
export const LLMApiKeys = {
  openai: process.env.LLM_OPENAI_API_KEY || '',
  gemini: process.env.LLM_GEMINI_API_KEY || '',
  anthropic: process.env.LLM_ANTHROPIC_API_KEY || '',
  // Local servers authenticate nothing, but an entry must exist so the bootstrap's
  // "key required" check can be satisfied without special-casing each provider.
  ollama: process.env.LLM_OLLAMA_API_KEY || 'not-needed',
  llamacpp: process.env.LLM_LLAMACPP_API_KEY || 'not-needed',
  'openai-compatible': process.env.LLM_COMPATIBLE_API_KEY || 'not-needed',
};

/**
 * Chat Completions endpoints for OpenAI-compatible providers.
 * Empty means "use the preset default" from handlers/compatibleProviders.js.
 * The `/v1` suffix is appended automatically when missing.
 */
export const LLMBaseURLs = {
  // The endpoint lives here and nowhere else. `LLM_OLLAMA_API_KEY` used to carry the host
  // for the native client; a URL left in it now aborts startup (server.js) instead of being
  // silently ignored, which would strand a remote host on the localhost default.
  ollama: process.env.LLM_OLLAMA_BASE_URL || '',
  llamacpp: process.env.LLM_LLAMACPP_BASE_URL || '',
  'openai-compatible': process.env.LLM_COMPATIBLE_BASE_URL || '',
};

/**
 * The model behind an Ollama / llama.cpp / OpenAI-compatible endpoint can see images
 * (a VLM). Opt-in: a text-only model answers 400 to an `image_url`, so photos are only
 * forwarded when this is 'true'. Does not apply to openai / anthropic / gemini.
 */
export const LLMCompatibleVision = process.env.LLM_COMPATIBLE_VISION === 'true';

/** Optional model override. Empty means "use the provider's default". */
export const LLMModel = process.env.LLM_MODEL || '';
export const MCPenable = process.env.MCP_ENABLE === 'true'; // Model Context Protocol

// eve agent orchestrator (gcs_eevee_assistant) — opt-in per chat via metadata.engine === 'eve',
// runs alongside the legacy MessageOrchestrator/mcpClient path, does not replace it.
export const EveEnable = process.env.EVE_ENABLE === 'true';

/**
 * Base URL of an eve agent, up to but NOT including `/v1`. eve has no endpoint that lists its
 * agents, so the registry lives here. A base without an `/eve` segment is the old `EVE_URL`
 * shape (`http://host:2000`, where the client added `/eve/v1`), so `/eve` is appended.
 */
export const normalizeEveBase = (url) => {
  const base = String(url).trim().replace(/\/+$/, '');
  return /\/eve(\/|$)/.test(new URL(base).pathname + '/') ? base : `${base}/eve`;
};

/**
 * What `EVE_AGENTS` says, split in the two things the GCS does with it: `agents` (name → base URL, what the eve client
 * talks to) and `info` (name → `{ description, suggestions }`, what the chat's agent picker shows: eve has no endpoint
 * that describes its agents). Each value is the URL (`"http://localhost:3300/eve/assistant"`) or an object that adds the
 * description to it (`{"url": "…", "description": "…", "suggestions": ["…"]}`); the two forms mix freely.
 * @param {string|object} raw the JSON text of `EVE_AGENTS`, or the object already parsed
 * @returns {{ agents: Record<string, string>, info: Record<string, { description: string, suggestions: string[] }> }}
 * @throws {Error} naming the agent whose entry is wrong: a boot error, like an unparseable JSON
 */
export const parseEveAgentsConfig = (raw) => {
  const entries = typeof raw === 'string' ? JSON.parse(raw) : raw;
  const agents = {};
  const info = {};
  for (const [name, value] of Object.entries(entries)) {
    const entry = typeof value === 'string' ? { url: value } : value;
    if (!entry || typeof entry !== 'object' || typeof entry.url !== 'string' || !entry.url.trim()) {
      throw new Error(`EVE_AGENTS['${name}']: a URL, or an object with a "url"`);
    }
    if (entry.description !== undefined && typeof entry.description !== 'string') {
      throw new Error(`EVE_AGENTS['${name}'].description must be a string`);
    }
    const badSuggestions =
      entry.suggestions !== undefined &&
      !(Array.isArray(entry.suggestions) && entry.suggestions.every((s) => typeof s === 'string'));
    if (badSuggestions) throw new Error(`EVE_AGENTS['${name}'].suggestions must be a list of strings`);
    agents[name] = normalizeEveBase(entry.url);
    info[name] = { description: entry.description?.trim() ?? '', suggestions: entry.suggestions ?? [] };
  }
  return { agents, info };
};

/**
 * Agent name → base URL. `EVE_AGENTS` is a JSON object (`{"assistant":"http://localhost:3300/eve/assistant"}`,
 * what `dev:all` serves; see `parseEveAgentsConfig` for the form that also describes the agent); without it, `EVE_URL`
 * is the one agent `assistant` (`dev:assistant`, :2000).
 */
const eveAgentsConfig = process.env.EVE_AGENTS
  ? parseEveAgentsConfig(process.env.EVE_AGENTS)
  : parseEveAgentsConfig({ assistant: process.env.EVE_URL || 'http://127.0.0.1:2000' });
export const EveAgents = eveAgentsConfig.agents;
/** Agent name → `{ description, suggestions }`, for the chat's agent picker. */
export const EveAgentInfo = eveAgentsConfig.info;
export const EveDefaultAgent = process.env.EVE_DEFAULT_AGENT || Object.keys(EveAgents)[0];

/**
 * The agent a NEW chat of the panel starts with: a legacy profile or an eve agent, by name (`chatAgentRegistry`).
 * Empty = the legacy `default` profile. A name that matches no agent falls back to the first one, with a warning.
 * It is the choice the UI preselects, not what `POST /chats` does with no agent: that stays legacy, as it always was.
 * `EVE_DEFAULT_AGENT` is another thing: which EVE agent answers when only the engine is known.
 */
export const ChatDefaultAgent = (process.env.CHAT_DEFAULT_AGENT || '').trim();

const VALID_MCP_TRANSPORTS = ['stdio', 'http', 'sse'];
let _MCPconfig = {};
const raw = process.env.MCP_CONFIG;
if (raw) {
  try {
    _MCPconfig = JSON.parse(raw);
    if (!VALID_MCP_TRANSPORTS.includes(_MCPconfig.transport)) {
      throw new Error(`Unknown transport '${_MCPconfig.transport}'. Valid: ${VALID_MCP_TRANSPORTS.join(', ')}`);
    }
    logger.info('MCP config loaded', _MCPconfig);
  } catch (err) {
    logger.error('Invalid MCP_CONFIG:', err.message);
    _MCPconfig = {};
  }
}
export const MCPconfig = _MCPconfig; // MCP configuration file

// How long a tool call may run before the client gives up. The SDK's own default is 60 s, which
// cut `wait_seconds` (up to 300 s) at exactly 60 s with "MCP error -32001: Request timed out".
const MCP_TOOL_TIMEOUT_DEFAULT_MS = 330_000;
const _mcpToolTimeout = Number(process.env.MCP_TOOL_TIMEOUT_MS);
export const MCPToolTimeoutMs =
  Number.isFinite(_mcpToolTimeout) && _mcpToolTimeout > 0 ? _mcpToolTimeout : MCP_TOOL_TIMEOUT_DEFAULT_MS;

// A hung provider used to hold the chat's lock forever: OpenAI, Anthropic and Gemini ran on their SDK's
// default (10 min and up). `LLM_REQUEST_TIMEOUT_MS` bounds ONE request (5 min: a reasoning model at
// high effort takes minutes without streaming), `CHAT_TURN_DEADLINE_MS` the whole turn (every request
// + tool of its loop; 0 = no deadline). The OpenAI-compatible handler keeps its own, longer timeout:
// a local model may take minutes to read a prompt.
const positiveMs = (name, fallback, { allowZero = false } = {}) => {
  const value = Number(process.env[name]);
  if (!Number.isFinite(value) || value < 0 || (value === 0 && !allowZero)) return fallback;
  return value;
};
export const LLMRequestTimeoutMs = positiveMs('LLM_REQUEST_TIMEOUT_MS', 300_000);
export const ChatTurnDeadlineMs = positiveMs('CHAT_TURN_DEADLINE_MS', 600_000, { allowZero: true });

// Tools the chat agent may not execute without an explicit human approval.
// Default-deny would be safer but breaks every read-only tool, so this is an
// explicit list of the tools that move a real aircraft.
export const TOOL_APPROVAL_REQUIRED = (
  process.env.TOOL_APPROVAL_REQUIRED ??
  // Pausing is not here: it only stops, and the monitor may need it at once. Nor waiting at an obstacle or
  // proposing a relief: they move nothing. answer_failure_decision is here because one answer is abort_all.
  'load_mission_to_uav,start_mission,request_mission,resume_mission,abort_mission,resume_task,abort_task,' +
    'execute_obstacle_manoeuvre,launch_relief,answer_failure_decision'
)
  .split(',')
  .map((name) => name.trim())
  .filter(Boolean);

export const TOOL_APPROVAL_TTL_MS = Number(process.env.TOOL_APPROVAL_TTL_MS) || 300000;
export const TOOL_APPROVAL_SWEEP_INTERVAL_MS = Number(process.env.TOOL_APPROVAL_SWEEP_INTERVAL_MS) || 30000;

// A subagent still `running` after this long is given up: its parent is told it failed (models/chat/legacy/subAgentSweeper.js).
// Each of its turns already has CHAT_TURN_DEADLINE_MS, but nothing bounded the run as a whole, and a subagent that
// never makes its final call left the parent waiting forever. 0 = never.
export const SUBAGENT_TTL_MS = process.env.SUBAGENT_TTL_MS === undefined ? 1800000 : Number(process.env.SUBAGENT_TTL_MS) || 0;
export const SUBAGENT_SWEEP_INTERVAL_MS = Number(process.env.SUBAGENT_SWEEP_INTERVAL_MS) || 60000;

// ON by default, and opt-OUT rather than opt-in: a safety gate that a missing
// env var silently disables is not a safety gate. Set to 'false' explicitly to
// let the agent fly without asking — e.g. an automated simulation run.
export const TOOL_APPROVAL_ENFORCE = process.env.TOOL_APPROVAL_ENFORCE !== 'false';

export const missionsConfigData = '../data/missionConfig.yaml';
// intervals
export const mapLatitude = Number(process.env.MAP_LATITUDE) || 37.19384681403371;
export const mapLongitude = Number(process.env.MAP_LONGITUDE) || -6.702598762315071;
export const mapZoom = Number(process.env.MAP_ZOOM) || 15;
export const WS_PING_INTERVAL_MS = Number(process.env.WS_PING_INTERVAL_MS) || 30000;
export const WS_POSITIONS_INTERVAL_MS = Number(process.env.WS_POSITIONS_INTERVAL_MS) || 500; // POSITION_UPDATED batch flush tick (see positionBroadcastBatcher.js)
export const WS_RAW_INSPECT_INTERVAL_MS = Number(process.env.WS_RAW_INSPECT_INTERVAL_MS) || 100; // min gap between raw messages sent to one inspecting client per slot (see models/inspect/rawTap.js)
export const WS_STATE_INTERVAL_MS = Number(process.env.WS_STATE_INTERVAL_MS) || 10000;
export const ROS_URL = process.env.ROS_URL || 'ws://127.0.0.1:9090';
export const ROS_RECONNECT_INTERVAL_MS = Number(process.env.ROS_RECONNECT_INTERVAL_MS) || 30000;
// Opt-out. A ROS device is subscribed only once its topics exist (models/ros/rosDiscovery.js),
// so the graph is not filled with subscribers of devices that are registered but not running. It leans on
// rosapi: 'false' brings back the old behaviour (subscribe every registered device at connect).
export const ROS_LAZY_SUBSCRIBE = process.env.ROS_LAZY_SUBSCRIBE !== 'false';
export const ROS_DISCOVERY_INTERVAL_MS = Number(process.env.ROS_DISCOVERY_INTERVAL_MS) || 10000;
export const DEVICE_CHECK_INTERVAL_MS =Number(process.env.DEVICE_CHECK_INTERVAL_MS) || 5000;
export const DEVICE_UPDATE_INTERVAL_MS = Number(process.env.DEVICE_UPDATE_INTERVAL_MS) || 2000;
export const DEVICE_TIMEOUT_MS = Number(process.env.DEVICE_TIMEOUT_MS) || 30000;
// A `battery_low` Event fires once when a device's battery drops below BATTERY_LOW_PERCENT and is armed again when it
// climbs back to BATTERY_LOW_PERCENT + BATTERY_LOW_RESET_MARGIN (so a level hovering at the limit does not flood).
// One global value for now; per device model is the next step (see TODO).
export const BATTERY_LOW_PERCENT = Number(process.env.BATTERY_LOW_PERCENT) || 20;
export const BATTERY_LOW_RESET_MARGIN = Number(process.env.BATTERY_LOW_RESET_MARGIN) || 5;
// The lowest battery (%) a task may take off with (missionValidator.batteryProblems); a device model's `min_takeoff_battery`
// wins. Above BATTERY_LOW_PERCENT on purpose: a drone must not launch only to raise `battery_low` at once.
export const BATTERY_MIN_TAKEOFF_PERCENT = Number(process.env.BATTERY_MIN_TAKEOFF_PERCENT) || 30;
// A setting where 0 means "off" (`Number(x) || default` would turn it back on). Unset or empty is the default.
const zeroOr = (name, fallback) => {
  const raw = process.env[name]?.trim();
  const value = raw ? Number(raw) : NaN;
  return Number.isFinite(value) && value >= 0 ? value : fallback;
};
// How long a running task tolerates a link loss (`connection_lost`) before the dispatcher closes it as ERROR.
// 0 (default) = never auto-close on link loss, so long-range / BVLOS missions reconnect and resume automatically.
export const MISSION_LINK_LOSS_TIMEOUT_MS = zeroOr('MISSION_LINK_LOSS_TIMEOUT_MS', 0);
// Mission incidents (models/mission/missionIncidents.js): how long a condition must hold to be raised and to be
// cleared (FAILSAFE, LINK_LOST, NO_PROGRESS and OBSTACLE_BLOCKED are raised at once). INCIDENT_DEBOUNCE overrides
// them per code, as JSON: {"DEVIATION":{"raiseMs":5000,"clearMs":10000}}.
export const INCIDENT_RAISE_MS = zeroOr('INCIDENT_RAISE_MS', 3000);
export const INCIDENT_CLEAR_MS = zeroOr('INCIDENT_CLEAR_MS', 5000);
export const INCIDENT_DEBOUNCE = process.env.INCIDENT_DEBOUNCE || '';
export const INCIDENT_NO_PROGRESS_MS = zeroOr('INCIDENT_NO_PROGRESS_MS', 30000); // 0 = not checked
export const INCIDENT_PROGRESS_MIN_M = zeroOr('INCIDENT_PROGRESS_MIN_M', 2); // smaller moves are not progress
export const INCIDENT_OBSTACLE_M = zeroOr('INCIDENT_OBSTACLE_M', 3); // closer than this, a stall is OBSTACLE_BLOCKED
// An obstacle distance older than this is no data (null) again.
export const OBSTACLE_STALE_MS = Number(process.env.OBSTACLE_STALE_MS) || 10000;
// How far (m) a device may be from the first waypoint of its first task for a mission to be loaded or commanded
// (models/mission/preflight.js). 0 = not checked.
export const PREFLIGHT_MAX_DISTANCE_M = zeroOr('PREFLIGHT_MAX_DISTANCE_M', 50);
// How long a loaded mission waits for its command before it is cancelled and its devices are free again. 0 = never.
export const MISSION_WAIT_TTL_MS = zeroOr('MISSION_WAIT_TTL_MS', 1800000);
// A task held after a battery wait: how long the auto takeoff countdown lasts, and how long the device must look
// ready (online, charged, home received, on the ground) before its takeoff is offered or counted down.
export const TAKEOFF_COUNTDOWN_MS = zeroOr('TAKEOFF_COUNTDOWN_MS', 60000);
export const TAKEOFF_STABLE_MS = zeroOr('TAKEOFF_STABLE_MS', 5000);
// Pause / resume / abort (models/mission/missionControl.js): how long telemetry has to show that a device obeyed, how
// long it must stay still when its telemetry says no flight mode, and the gap between two ReturnHome of one mission.
export const CONTROL_CONFIRM_TIMEOUT_MS = Number(process.env.CONTROL_CONFIRM_TIMEOUT_MS) || 10000;
export const CONTROL_STILL_MS = Number(process.env.CONTROL_STILL_MS) || 3000;
export const ABORT_RETURN_INTERVAL_MS = zeroOr('ABORT_RETURN_INTERVAL_MS', 15000);
// Monitor agent (models/chat/missionMonitor.js): the GCS wakes one eve chat per running mission. Off by default, needs
// EVE_ENABLE and the agent in EVE_AGENTS. Whether it may act is set in the eve repo (MONITOR_SHADOW), not here.
export const MONITOR_ENABLE = process.env.MONITOR_ENABLE === 'true';
export const MONITOR_AGENT = process.env.MONITOR_AGENT || 'monitor';
export const MONITOR_SUMMARY_MS = zeroOr('MONITOR_SUMMARY_MS', 120000); // 0 = no periodic summary
export const MONITOR_COALESCE_MS = zeroOr('MONITOR_COALESCE_MS', 3000); // incidents this close make one message
export const MONITOR_MAX_TURNS = zeroOr('MONITOR_MAX_TURNS', 40); // per mission
export const MONITOR_LANGUAGE = process.env.MONITOR_LANGUAGE || 'English'; // the operator's language
// Obstacle assistance (models/mission/obstacleAssist.js): the steps the GCS may propose to a blocked multirotor, their
// bounds (m, m/s) and timings.
export const MANOEUVRE_LIMITS = Object.freeze({
  stepM: Math.min(Number(process.env.MANOEUVRE_STEP_M) || 5, 10), // sidestep
  climbM: Math.min(Number(process.env.MANOEUVRE_CLIMB_M) || 5, 10),
  speedMs: Math.min(Number(process.env.MANOEUVRE_SPEED_MS) || 1, 3),
  sensorMarginM: Number(process.env.MANOEUVRE_SENSOR_MARGIN_M) || 3, // free distance beyond the step
  sensorMaxAgeMs: Number(process.env.MANOEUVRE_SENSOR_MAX_AGE_MS) || 2000, // sensor and pose telemetry
  maxHeightM: Number(process.env.MANOEUVRE_MAX_HEIGHT_M) || 120, // over home
  maxClimbM: Number(process.env.MANOEUVRE_MAX_CLIMB_M) || 15, // over where it was blocked
  maxOffsetM: Number(process.env.MANOEUVRE_MAX_OFFSET_M) || 15, // from where it was blocked
  separationM: Number(process.env.MANOEUVRE_SEPARATION_M) || 10, // to other vehicles and their routes
  obstacleClearanceM: Number(process.env.MANOEUVRE_OBSTACLE_CLEARANCE_M) || 3, // to catalog obstacles
  maxAttempts: Number(process.env.MANOEUVRE_MAX_ATTEMPTS) || 4, // per block (task + waypoint)
  stillMs: Number(process.env.MANOEUVRE_STILL_MS) || 3000, // stopped this long = holding
  // Time for a person to approve. Not what keeps it safe: everything is checked again right before the order.
  proposalTtlMs: Number(process.env.MANOEUVRE_PROPOSAL_TTL_MS) || 120000,
  timeoutMs: Number(process.env.MANOEUVRE_TIMEOUT_MS) || 20000, // to reach the target
  waitMs: Number(process.env.MANOEUVRE_WAIT_MS) || 15000, // the `wait` manoeuvre
  lidarWaitMs: Number(process.env.MANOEUVRE_LIDAR_WAIT_MS) || 1500,
});
export const SCHEDULE_TICK_MS = Number(process.env.SCHEDULE_TICK_MS) || 5000; // how often missionScheduler looks at the clock
// Whether a plan may take off without a person confirming it (a request's plan, or a schedule with `autoLaunch`).
export const allowLaunchAutomaticMission = process.env.ALLOW_LAUNCH_AUTOMATIC_MISSION?.trim() !== 'false';
// How long before a scheduled takeoff the operator is told and asked to confirm it.
export const SCHEDULE_NOTICE_MS = zeroOr('SCHEDULE_NOTICE_MS', 300000);
export const WP_ACCEPTANCE_RADIUS_M = Number(process.env.WP_ACCEPTANCE_RADIUS_M) || 2; // a waypoint counts as reached within this distance (missionWpTracking); a device model's `wp_acceptance_radius` wins
export const FILE_DOWNLOAD_TIMEOUT_MS = Number(process.env.FILE_DOWNLOAD_TIMEOUT_MS) || 600000; // a device that has not brought its mission files by then is released without them (missionExecutionSM)
export const TELEMETRY_CHECK_INTERVAL_MS = Number(process.env.TELEMETRY_CHECK_INTERVAL_MS) || 2000; // per-slot watchdog tick (see models/inspect/telemetryWatchdog.js)
export const TELEMETRY_SLOT_TIMEOUT_MS = Number(process.env.TELEMETRY_SLOT_TIMEOUT_MS) || 5000; // a slot silent this long is stale; a subscriber may override it with `timeout_s`
// How long an `on_failure: ask` decision waits for the operator before it means `continue` (missionFailure.js).
export const FAILURE_ASK_TIMEOUT_MS = Number(process.env.FAILURE_ASK_TIMEOUT_MS) || 120000;
// Radio link quality (models/radio/): the GCS's Ubiquiti AP is polled over SNMP and each station (the radio on board a
// drone) is matched to a device by `attributes.radioIp` / `radioMac`. Off while RADIO_AP_HOST is empty.
export const RADIO_AP_HOST = process.env.RADIO_AP_HOST || '';
export const RADIO_AP_COMMUNITY = process.env.RADIO_AP_COMMUNITY || 'public';
export const RADIO_SNMP_VERSION = process.env.RADIO_SNMP_VERSION === '2c' ? '2c' : '1'; // AirOS 8 of 2018 answers v1 only
export const RADIO_POLL_INTERVAL_MS = Number(process.env.RADIO_POLL_INTERVAL_MS) || 3000;
export const RADIO_SNMP_TIMEOUT_MS = Number(process.env.RADIO_SNMP_TIMEOUT_MS) || 2000;
// Ping to the onboard computer of each device that has `attributes.companionIp` (models/radio/hostPingMonitor.js).
// Opt-out: it only touches devices that set the address, and needs Linux `ping` on the server host.
export const PING_ENABLE = process.env.PING_ENABLE !== 'false';
export const PING_INTERVAL_MS = Number(process.env.PING_INTERVAL_MS) || 2000;
export const PING_WINDOW = Number(process.env.PING_WINDOW) || 20; // samples kept per device
// config files
// One file per interface ("category"), named after its key: models/interfaces/interfaceStore.js.
export const interfacesDir = path.join(__dirname, 'devices', 'interfaces');
// One file per device model (what a vehicle is): models/deviceModels/.
export const deviceModelsDir = path.join(__dirname, 'devices', 'device_models');
// The ones that are not for the repo (a private vehicle): same layout, in data/ (ignored by git) like the custom element types.
export const userDeviceModelsDir = path.join(__dirname, '..', 'data', 'device-models');
// What a vehicle can do, and which commands / slots implement it: models/capabilities/.
export const capabilitiesFile = path.join(__dirname, 'devices', 'capabilities.yaml');
export const missionSchema = '../config/devices/mission_schema.yaml';
export const commandSchema = '../config/devices/command_schema.yaml';
