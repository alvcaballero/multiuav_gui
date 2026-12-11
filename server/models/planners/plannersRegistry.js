import { readDataFile } from '../../common/utils.js';
import { PlannersFile } from '../../config/config.js';
import { missionLogger as logger } from '../../common/logger.js';
import { plannersFileSchema, PLANNER_PROTOCOL } from '../../schemas/zod/planner.js';
import { createSmartFliesAdapter } from './adapters/smartFlies.js';
import { createBuiltinAdapter } from './adapters/builtin.js';
import { BUILTIN_MANIFEST } from './builtin/nearestNeighbor.js';
import { manifestProblems, plannerMismatch } from './plannerSupport.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { VEHICLE_TYPE } from '../../config/status.js';

// The planners the GCS can ask for a mission (config/planning/planners.yaml, docs/decisions/planner-api.md).
// Each one is checked at boot and enabled only if it answers; a planner that is down never stops the
// server, it is looked at again every RETRY_MS.

const RETRY_MS = 30000;

export const PLANNER_ERROR = Object.freeze({
  NO_PLANNER: 'NO_PLANNER', // none enabled (or the file is invalid)
  UNKNOWN: 'UNKNOWN', // the request names a planner that is not in the file
  DISABLED: 'DISABLED', // the request names one that does not answer
  UNSUPPORTED: 'UNSUPPORTED', // the planner (or every enabled one) does not plan this mission type
});

// The names a manifest may use: the vehicle types and the capability catalog.
const defaultCatalogs = () => ({
  vehicleTypes: Object.values(VEHICLE_TYPE),
  capabilityNames: Object.keys(deviceModelsModel.getCapabilities()),
});

export class PlannerError extends Error {
  constructor(code, message) {
    super(message);
    this.name = 'PlannerError';
    this.code = code;
  }
}

const ADAPTERS = {
  [PLANNER_PROTOCOL.SMART_FLIES]: (planner) =>
    createSmartFliesAdapter({ url: planner.url, headers: planner.headers, logger }),
  [PLANNER_PROTOCOL.BUILTIN]: () => createBuiltinAdapter(),
};

const defaultCreateAdapter = (planner) => ADAPTERS[planner.protocol](planner);

/**
 * @param {unknown} raw the parsed planners.yaml
 * @returns {{ planners: object[], problems: string[] }} an invalid file gives no planners and why
 */
export function parsePlannersConfig(raw) {
  const result = plannersFileSchema.safeParse(raw ?? {});
  if (result.success) return { planners: result.data.planners, problems: [] };
  const problems = result.error.issues.map((issue) => `${issue.path.join('.') || '(file)'}: ${issue.message}`);
  return { planners: [], problems };
}

export class PlannersRegistry {
  /**
   * @param {object} [options] injectable for tests
   * @param {() => unknown} [options.readConfig] the raw planners file
   * @param {(planner: object) => object} [options.createAdapter]
   * @param {() => { vehicleTypes: string[], capabilityNames: string[] }} [options.catalogs] names a manifest may use
   * @param {number} [options.retryMs]
   */
  constructor({
    readConfig = () => readDataFile(PlannersFile),
    createAdapter = defaultCreateAdapter,
    catalogs = defaultCatalogs,
    retryMs = RETRY_MS,
  } = {}) {
    this.readConfig = readConfig;
    this.createAdapter = createAdapter;
    this.catalogs = catalogs;
    this.retryMs = retryMs;
    this.entries = new Map(); // id -> { ...planner, adapter, enabled, reason, invalid }
    this.configProblems = [];
    this.timer = null;
  }

  /** Reads the file and checks every planner. Resolves when the first check is done; never rejects. */
  async init() {
    this.stop();
    this.entries.clear();
    if (process.env.PLANNING_HOST || process.env.PLANNING_SERVER) {
      logger.warn(
        'PLANNING_HOST / PLANNING_SERVER are not read any more: declare the planner in config/planning/planners.yaml'
      );
    }
    const { planners, problems } = parsePlannersConfig(this.readConfig());
    this.configProblems = problems;
    if (problems.length > 0) logger.error(`planners file is invalid, no planner enabled: ${problems.join('; ')}`);
    const catalogs = this.catalogs();
    for (const declared of planners) {
      // The builtin's manifest is the code's (the file cannot declare it); the others bring theirs.
      const planner =
        declared.protocol === PLANNER_PROTOCOL.BUILTIN ? { ...declared, manifest: BUILTIN_MANIFEST } : declared;
      // A manifest naming something that does not exist would leave the planner with no device and no error:
      // it is not enabled, and it is not even asked (it is the file that is wrong, not the planner that is down).
      const wrong = manifestProblems(planner.manifest, catalogs);
      if (wrong.length > 0) logger.error(`planner ${planner.id}: invalid manifest: ${wrong.join('; ')}`);
      this.entries.set(planner.id, {
        ...planner,
        adapter: this.createAdapter(planner),
        enabled: false,
        invalid: wrong.length > 0,
        reason: wrong.length > 0 ? `invalid manifest: ${wrong.join('; ')}` : 'not checked yet',
      });
    }
    await this.recheck({ all: true });
    for (const entry of this.entries.values()) {
      logger.info(
        `planner ${entry.id} (${entry.url ?? 'inside the GCS'}): ${entry.enabled ? 'enabled' : `disabled, ${entry.reason}`}`
      );
    }
    if (this.entries.size > 0) {
      this.timer = setInterval(() => this.recheck().catch(() => {}), this.retryMs);
      this.timer.unref?.();
    }
  }

  stop() {
    if (this.timer) clearInterval(this.timer);
    this.timer = null;
  }

  /** Checks the disabled planners (every planner with `all`) and logs only the ones that change. */
  async recheck({ all = false } = {}) {
    const pending = [...this.entries.values()].filter((entry) => !entry.invalid && (all || !entry.enabled));
    await Promise.all(
      pending.map(async (entry) => {
        const wasEnabled = entry.enabled;
        let verdict;
        try {
          verdict = await entry.adapter.check();
        } catch (err) {
          verdict = { ok: false, reason: err.message };
        }
        entry.enabled = verdict.ok;
        entry.reason = verdict.ok ? null : (verdict.reason ?? 'does not answer');
        if (!all && entry.enabled && !wasEnabled) logger.info(`planner ${entry.id} is up, enabled`);
      })
    );
  }

  /** What `GET /planners` will return: the file as declared plus its state. */
  list() {
    return [...this.entries.values()].map(
      ({ adapter: _adapter, headers: _headers, invalid: _invalid, ...planner }) => planner
    );
  }

  get(id) {
    return this.entries.get(id) ?? null;
  }

  /**
   * The planner a request goes to: the one it names, else the default, else the first enabled, among the ones
   * that plan the mission type (`missionType`, when given: `{ case, type, name? }`).
   * A planner named and down (or that does not plan it) is an error, never a silent switch to another one:
   * changing the planner changes the plan.
   * @param {string} [requestedId]
   * @param {import('./plannerSupport.js').MissionTypeInfo & { name?: string }} [missionType]
   * @returns the registry entry (`adapter`, `timeoutS`, `manifest`…)
   * @throws {PlannerError}
   */
  select(requestedId, missionType = null) {
    const mismatchOf = (entry) => (missionType ? plannerMismatch(entry.manifest, missionType) : null);
    if (requestedId != null) {
      const entry = this.entries.get(requestedId);
      if (!entry) throw new PlannerError(PLANNER_ERROR.UNKNOWN, `El planificador '${requestedId}' no está registrado`);
      if (!entry.enabled) {
        throw new PlannerError(
          PLANNER_ERROR.DISABLED,
          `El planificador '${requestedId}' no está disponible: ${entry.reason}`
        );
      }
      const mismatch = mismatchOf(entry);
      if (mismatch) {
        throw new PlannerError(
          PLANNER_ERROR.UNSUPPORTED,
          `El planificador '${requestedId}' no planifica '${missionType.name ?? `case ${missionType.case}`}': ${mismatch}`
        );
      }
      return entry;
    }
    const enabled = [...this.entries.values()].filter((entry) => entry.enabled);
    const supporting = enabled.filter((entry) => !mismatchOf(entry));
    const chosen = supporting.find((entry) => entry.default) ?? supporting[0];
    if (chosen) return chosen;
    if (enabled.length > 0) {
      const why = enabled.map((entry) => `${entry.id}: ${mismatchOf(entry)}`).join('; ');
      throw new PlannerError(
        PLANNER_ERROR.UNSUPPORTED,
        `Ningún planificador disponible planifica '${missionType.name ?? `case ${missionType.case}`}' (${why})`
      );
    }
    const why =
      this.configProblems.length > 0
        ? `planners.yaml inválido: ${this.configProblems.join('; ')}`
        : this.entries.size === 0
          ? 'no hay ninguno registrado en planners.yaml'
          : `ninguno responde (${[...this.entries.values()].map((e) => `${e.id}: ${e.reason}`).join('; ')})`;
    throw new PlannerError(PLANNER_ERROR.NO_PLANNER, `No hay ningún planificador disponible: ${why}`);
  }
}

export const plannersRegistry = new PlannersRegistry();
