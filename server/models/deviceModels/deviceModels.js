// Device models at runtime: what each vehicle is (docs/decisions/vehicle-platforms.md › F2). A device
// is a model + one of the interfaces that model lists (its `category`); this module says which pairs work.
import { readFileSync } from 'node:fs';
import { parse, parseDocument } from 'yaml';
import { capabilitiesFile, deviceModelsDir, userDeviceModelsDir } from '../../config/config.js';
import { logger } from '../../common/logger.js';
import { categoryModel } from '../category.js';
import {
  buildCapabilityCatalog,
  capabilityOfCommand,
  capabilityOfMissionItem,
  capabilityOfSlot,
  effectiveCapabilities,
} from '../capabilities/capabilityCatalog.js';
import {
  buildDeviceModelCatalog,
  defaultModelOf,
  genericModelOf,
  incompatibility,
  loadDeviceModels,
  modelInterfaceProblem,
} from './deviceModelCatalog.js';
import {
  deleteUserDeviceModel,
  readDeviceModelDir,
  readRawDeviceModelText,
  writeUserDeviceModel,
} from './deviceModelStore.js';
import { isInterfaceKey, INTERFACE_KEY } from '../interfaces/interfaceStore.js';
import { formatProblem } from '../interfaces/interfaceCatalog.js';

const GLB_MAGIC = 0x46546c67; // 'glTF'

/** A write to the user device model catalog the API refuses: `errors` are `{ path, message }`. */
export class DeviceModelError extends Error {
  constructor(status, message, errors = []) {
    super(message);
    this.status = status;
    this.errors = errors;
  }
}

function reportProblems(problems) {
  if (problems.length === 0) return;
  for (const p of problems) logger.error(`device model ${formatProblem(p)}`);
  if (process.env.LOG_LEVEL === 'debug') throw new Error(`device models: ${problems.map(formatProblem).join('; ')}`);
}

// Every interface a model lists must exist and be one that can drive it: the list is written by hand,
// the compatibility rule (vehicle type + firmware) checks it. A model with a wrong entry is not
// loaded, like an invalid file: its devices are reported at boot instead of offered a dead interface.
function listedInterfaceProblems(catalog) {
  const problems = [];
  const interfaces = categoryModel.getCatalog();
  for (const [modelKey, model] of Object.entries(catalog)) {
    for (const interfaceKey of model.interfaces) {
      const iface = interfaces[interfaceKey];
      const why = iface
        ? incompatibility(modelKey, model, interfaceKey, iface)
        : `lists interface '${interfaceKey}', which does not exist (or was not loaded)`;
      if (why) problems.push({ path: [modelKey, 'interfaces', interfaceKey], message: why });
    }
  }
  return problems;
}

const capabilitiesLoaded = buildCapabilityCatalog(
  parse(readFileSync(capabilitiesFile, 'utf8')),
  categoryModel.missionKeys()
);
const capabilities = capabilitiesLoaded.catalog;

// A model may only name capabilities of the catalog: a typo would silently take the capability away.
function capabilityNameProblems(catalog) {
  const problems = [];
  for (const [modelKey, model] of Object.entries(catalog)) {
    if (model.capabilities === '*') continue;
    for (const name of Object.keys(model.capabilities)) {
      if (!capabilities[name]) problems.push({ path: [modelKey, 'capabilities', name], message: `unknown capability '${name}'` });
    }
  }
  return problems;
}

let activeBuiltinDir = deviceModelsDir;
let activeUserDir = userDeviceModelsDir;
let builtinKeys = new Set();
let rawModels = {};
let models = {};
let assets = {};

function loadAllCatalogs() {
  const builtin = readDeviceModelDir(activeBuiltinDir);
  const loaded = loadDeviceModels(activeBuiltinDir, activeUserDir);
  const listProblems = [...listedInterfaceProblems(loaded.catalog), ...capabilityNameProblems(loaded.catalog)];
  const nextModels = Object.fromEntries(
    Object.entries(loaded.catalog).filter(([key]) => !listProblems.some((p) => p.path[0] === key))
  );
  // 3D files kept in a model's folder (repo or data/device-models/), of the models that loaded.
  const nextAssets = Object.fromEntries(Object.entries(loaded.assets).filter(([key]) => key in nextModels));
  builtinKeys = new Set(Object.keys(builtin.raw));
  rawModels = loaded.raw;
  models = nextModels;
  assets = nextAssets;
  return [...loaded.problems, ...listProblems];
}

/**
 * What the client loads for the 3D model of `key`, or null: the file in its own folder (a URL the server
 * serves), else its `model3d`: another model's folder (x500_aerosub draws what x500 does) or, failing that, a
 * key of the client's own models. A model with no file falls to the generic of its type (platformOf), as does
 * a device whose private model this installation lacks.
 */
const model3dOf = (key) => {
  if (Object.hasOwn(assets, key)) return `/api/device-models/${key}/model`;
  const ref = models[key]?.model3d;
  if (!ref) return null;
  return Object.hasOwn(assets, ref) ? `/api/device-models/${ref}/model` : ref;
};

// An interface's `defaultModel` (what a device created without a model gets, e.g. by the MCP) must
// exist and list that interface.
function defaultModelProblems() {
  const problems = [];
  for (const [key, iface] of Object.entries(categoryModel.getCatalog())) {
    const modelKey = defaultModelOf(iface);
    const model = models[modelKey];
    const why = model ? modelInterfaceProblem(modelKey, model, key, iface) : `unknown device model '${modelKey}'`;
    if (why) problems.push({ path: [key, 'defaultModel'], message: why });
  }
  return problems;
}

// The blocks of a model a planner plans with (Smart-Flies' field names inside each one).
const PLANNING_BLOCKS = ['speeds', 'limits', 'vtol', 'physics', 'battery', 'obstacle_sensor'];

reportProblems(capabilitiesLoaded.problems.map((p) => ({ ...p, path: ['capabilities.yaml', ...p.path] })));
reportProblems(loadAllCatalogs());
reportProblems(defaultModelProblems());

export class deviceModelsModel {
  /** Re-reads the built-in and user device model folders without restarting the server. */
  static reload() {
    const problems = loadAllCatalogs();
    if (problems.length > 0) {
      for (const p of problems) logger.warn(`device model reload: ${formatProblem(p)}`);
    }
    return { count: Object.keys(models).length, problems };
  }

  /** Overrides the directories for isolated unit tests and reloads the catalog. */
  static _setDirsForTest(nextBuiltinDir = deviceModelsDir, nextUserDir = userDeviceModelsDir) {
    activeBuiltinDir = nextBuiltinDir;
    activeUserDir = nextUserDir;
    return this.reload();
  }

  static isCustom(key) {
    return Object.hasOwn(models, key) && !builtinKeys.has(key);
  }

  /** Returns raw YAML text and metadata for a device model, or null if not found. */
  static getRaw(key) {
    if (!Object.hasOwn(models, key)) return null;
    const yaml = readRawDeviceModelText([activeBuiltinDir, activeUserDir], key);
    if (yaml == null) return null;
    return { yaml, isCustom: !builtinKeys.has(key), hasModel3d: Object.hasOwn(assets, key) };
  }

  /**
   * Validates and saves a custom device model into `server/data/device-models/<key>/`, then reloads
   * the catalog in place. Built-in models cannot be overwritten.
   */
  static saveUserModel(key, { yamlText, glbBuffer = null, overwrite = false } = {}) {
    if (!isInterfaceKey(key)) {
      throw new DeviceModelError(400, `invalid device model key '${key}' (must match ${INTERFACE_KEY})`, [
        { path: ['key'], message: `must match ${INTERFACE_KEY}` },
      ]);
    }
    if (builtinKeys.has(key)) {
      throw new DeviceModelError(409, `cannot overwrite built-in device model '${key}'`);
    }
    if (!overwrite && Object.hasOwn(rawModels, key)) {
      throw new DeviceModelError(409, `device model '${key}' already exists`);
    }
    if (typeof yamlText !== 'string' || !yamlText.trim()) {
      throw new DeviceModelError(400, 'model.yaml content is required', [{ path: ['yaml'], message: 'required' }]);
    }
    const doc = parseDocument(yamlText);
    if (doc.errors.length) {
      const errors = doc.errors.map((err) => ({ path: [key], message: err.message }));
      throw new DeviceModelError(400, `invalid YAML: ${doc.errors[0].message}`, errors);
    }
    const parsed = doc.toJS();
    if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
      throw new DeviceModelError(400, 'model.yaml must define a YAML mapping', [
        { path: [key], message: 'expected a YAML object' },
      ]);
    }
    if (parsed.abstract) {
      throw new DeviceModelError(400, 'uploaded device models must be concrete (abstract: true is not allowed)', [
        { path: [key, 'abstract'], message: 'must not be abstract' },
      ]);
    }

    if (glbBuffer != null) {
      if (!Buffer.isBuffer(glbBuffer) || glbBuffer.length < 12 || glbBuffer.readUInt32LE(0) !== GLB_MAGIC) {
        throw new DeviceModelError(400, 'invalid GLB file: missing glTF binary header', [
          { path: ['glb'], message: 'invalid GLB header' },
        ]);
      }
    }

    // Validate the candidate model against the full catalog + interfaces + capabilities BEFORE touching disk.
    const candidateRaw = { ...rawModels, [key]: parsed };
    const { catalog, problems: catalogProblems } = buildDeviceModelCatalog(candidateRaw);
    const allProblems = [...catalogProblems, ...listedInterfaceProblems(catalog), ...capabilityNameProblems(catalog)];
    const ownProblems = allProblems.filter((p) => p.path[0] === key);
    if (ownProblems.length > 0 || !(key in catalog)) {
      const message = ownProblems.length
        ? ownProblems.map(formatProblem).join('; ')
        : `device model '${key}' did not resolve to a valid model`;
      throw new DeviceModelError(400, message, ownProblems);
    }

    writeUserDeviceModel(activeUserDir, key, { yamlText, glbBuffer });
    this.reload();
    return {
      name: key,
      isCustom: true,
      hasModel3d: Object.hasOwn(assets, key),
      ...models[key],
    };
  }

  /** Removes a custom device model from `server/data/device-models/` and reloads the catalog. */
  static deleteUserModel(key) {
    if (!isInterfaceKey(key)) {
      throw new DeviceModelError(400, `invalid device model key '${key}'`);
    }
    if (builtinKeys.has(key)) {
      throw new DeviceModelError(403, `cannot delete built-in device model '${key}'`);
    }
    if (!Object.hasOwn(rawModels, key)) {
      throw new DeviceModelError(404, `unknown device model '${key}'`);
    }
    deleteUserDeviceModel(activeUserDir, key);
    this.reload();
  }
  /** Every model, key → resolved definition. */
  static getAll() {
    return models;
  }

  static get(key) {
    return models[key];
  }

  /**
   * Every model, grouped by vehicle type; with `category`, only the ones that list it, its default
   * first (what an API client choosing for an existing interface needs).
   * @returns {{ name: string, isDefault: boolean, ...model }[]}
   */
  static list({ category } = {}) {
    const defaultKey = category ? this.defaultFor(category) : null;
    return Object.entries(models)
      .filter(([, model]) => !category || model.interfaces.includes(category))
      .map(([key, model]) => ({
        name: key,
        isDefault: key === defaultKey,
        isCustom: !builtinKeys.has(key),
        hasModel3d: Object.hasOwn(assets, key),
        ...model,
      }))
      .sort(
        (a, b) =>
          b.isDefault - a.isDefault ||
          a.vehicleType.localeCompare(b.vehicleType) ||
          a.name.startsWith('generic_') - b.name.startsWith('generic_') ||
          a.name.localeCompare(b.name)
      );
  }

  /** The interfaces a device of this model can use (its `interfaces`), or [] for an unknown model. */
  static interfacesOf(deviceModel) {
    return models[deviceModel]?.interfaces ?? [];
  }

  /** The model a device of `category` gets when none is given (null for an unknown category). */
  static defaultFor(category) {
    const iface = categoryModel.getCategory(category);
    return iface ? defaultModelOf(iface) : null;
  }

  /**
   * Why a device of this model cannot use this category, or null. Same shape as
   * categoryModel.deviceProblem, which is checked first (an unknown category is its problem).
   * @returns {{path: string[], message: string}|null}
   */
  static deviceProblem({ category, deviceModel }) {
    const iface = categoryModel.getCategory(category);
    if (!iface) return null;
    const model = models[deviceModel];
    if (!model) return { path: ['deviceModel'], message: `unknown device model '${deviceModel}'` };
    const why = modelInterfaceProblem(deviceModel, model, category, iface);
    return why ? { path: ['category'], message: why } : null;
  }

  /** The capability catalog (config/devices/capabilities.yaml), key → { label, description, commands, slots }. */
  static getCapabilities() {
    return capabilities;
  }

  /**
   * What THIS device can do: its model's capabilities (+ its own overrides,
   * `attributes.capabilities`) that its interface implements. A device with an unknown model keeps
   * everything its interface offers, as before device models existed.
   * @param {{ category: string, deviceModel?: string, attributes?: object }} device
   * @returns {Set<string>|null} null when its category is unknown: nothing to gate against (the boot
   *   already reports that device; gating it would only hide what little it has)
   */
  static capabilitiesOf(device) {
    const iface = categoryModel.getCategory(device?.category);
    if (!iface) return null;
    const overrides = device.attributes?.capabilities ?? {};
    const missionItems = categoryModel.missionItemsOf(device.category);
    return effectiveCapabilities(capabilities, models[device.deviceModel], iface, overrides, missionItems);
  }

  /** Whether `device` may carry a mission item (`kind` of MISSION_ITEM_KINDS) its capabilities own. */
  static allowsMissionItem(device, kind, item) {
    const capability = capabilityOfMissionItem(capabilities, kind, item);
    return !capability || (this.capabilitiesOf(device)?.has(capability) ?? true);
  }

  /**
   * What narrows the mission profile of its interface to what THIS device can do: the `restrict` that
   * categoryModel's mission getters take. Equipment (gimbal, camera) through its capabilities, physics
   * through its model's vehicle type (mission_schema.yaml `vehicleTypes`). An unknown model gives no
   * vehicle type: nothing is filtered by type, as nothing is gated for an unknown category.
   */
  static missionRestrictionOf(device) {
    const model = models[device?.deviceModel];
    return {
      vehicleType: model?.vehicleType ?? null,
      maxSpeed: device?.attributes?.maxSpeed ?? model?.speeds?.max ?? null,
      allows: (kind, item) => this.allowsMissionItem(device, kind, item),
    };
  }

  /** Whether `device` may be sent `command`: every device has the commands no capability owns. */
  static allowsCommand(device, command) {
    const capability = capabilityOfCommand(capabilities, command);
    return !capability || (this.capabilitiesOf(device)?.has(capability) ?? true);
  }

  /** Whether `device` gets telemetry slot `slot`: subscribed, expected by the watchdog, decoded. */
  static allowsSlot(device, slot) {
    const capability = capabilityOfSlot(capabilities, slot);
    return !capability || (this.capabilitiesOf(device)?.has(capability) ?? true);
  }

  /**
   * Why `overrides` (a device's `attributes.capabilities`) cannot apply to its model, or null: only
   * the capabilities the model declares can be switched (a device never gains one its model lacks),
   * and a `'*'` model has nothing to switch.
   */
  static capabilityOverrideProblem({ deviceModel, attributes }) {
    const overrides = attributes?.capabilities;
    if (!overrides || Object.keys(overrides).length === 0) return null;
    const model = models[deviceModel];
    const declared = model && model.capabilities !== '*' ? model.capabilities : {};
    const unknown = Object.keys(overrides).filter((name) => !(name in declared));
    if (unknown.length === 0) return null;
    return {
      path: ['attributes', 'capabilities', unknown[0]],
      message: `model '${deviceModel}' does not declare capability '${unknown[0]}' (it declares: ${Object.keys(declared).join(', ') || 'none'})`,
    };
  }

  /**
   * The camera streams and the file sources a request SENDS need the capability that serves them
   * (`camera_stream`, `file_download`): the forms only hide them for a unit without it. The same rule as the
   * client's `capabilityEnabled`: the capability the MODEL declares (`standard`, or `optional` switched on in the
   * unit's `attributes.capabilities`), never what its interface implements. A model that is unknown or `'*'` has
   * them all. Only what is sent is judged, not what is stored: a model change must not trap a device that kept
   * its sources.
   * @param {{ deviceModel?: string, attributes?: object, camera?: unknown[], files?: unknown[] }} device the device it
   *   leaves, with the `camera` / `files` of the request
   * @returns {{ path: string[], message: string } | null}
   */
  static sourcesProblem({ deviceModel, attributes, camera, files }) {
    const model = models[deviceModel];
    if (!model || model.capabilities === '*') return null;
    const declared = model.capabilities ?? {};
    const overrides = attributes?.capabilities ?? {};
    const has = (name) => name in declared && (overrides[name] ?? declared[name] === 'standard');
    const sources = [
      ['camera', camera, 'camera_stream'],
      ['files', files, 'file_download'],
    ];
    for (const [field, list, capability] of sources) {
      if (Array.isArray(list) && list.length > 0 && !has(capability)) {
        return { path: [field], message: `model '${deviceModel}' has no '${capability}' capability: it cannot have ${field}` };
      }
    }
    return null;
  }

  /**
   * What a planner is told about THIS device (docs/decisions/vehicle-platforms.md › F6): what it is, what it can
   * do (effective capabilities, as getAll) and its model's numbers. A block the model does not declare
   * is left out, never filled with a default: the planner then uses its own, as it does when it runs
   * without the GCS. An unknown model gives only the capabilities.
   * @param {{ category: string, deviceModel?: string, attributes?: object }} device
   */
  static planningProfileOf(device) {
    const model = models[device?.deviceModel];
    const capabilities = this.capabilitiesOf(device);
    const profile = {
      deviceModel: device?.deviceModel ?? null,
      vehicleType: model?.vehicleType ?? null,
      capabilities: capabilities ? [...capabilities].sort() : null,
    };
    if (!model) return profile;
    profile.label = model.label ?? device.deviceModel;
    if (model.firmware) profile.firmware = model.firmware;
    for (const block of PLANNING_BLOCKS) {
      if (model[block]) profile[block] = { ...model[block] };
    }
    const { flightTimeMin, maxSpeed } = device?.attributes ?? {};
    if (flightTimeMin != null) {
      profile.battery = { ...(profile.battery ?? {}), flight_time_min: flightTimeMin };
    }
    if (maxSpeed != null) {
      profile.speeds = { ...(profile.speeds ?? {}), max: maxSpeed };
    }
    return profile;
  }

  /**
   * What the client draws a device with. A model may leave out its icon or 3D model: the generic of
   * its vehicle type fills them, so a new model is drawn as what it is before it has its own.
   */
  /**
   * How close (m) to a waypoint counts as reaching it, as the model declares it; null when it does not
   * (the caller falls back to `WP_ACCEPTANCE_RADIUS_M`).
   * @param {string|undefined} deviceModel
   * @returns {number|null}
   */
  static wpAcceptanceRadiusOf(deviceModel) {
    return models[deviceModel]?.wp_acceptance_radius ?? null;
  }

  /**
   * The lowest battery (%) a task may take off with, as the model declares it; null when it does not
   * (the caller falls back to `BATTERY_MIN_TAKEOFF_PERCENT`).
   * @param {string|undefined} deviceModel
   * @returns {number|null}
   */
  static minTakeoffBatteryOf(deviceModel) {
    return models[deviceModel]?.min_takeoff_battery ?? null;
  }

  /**
   * The battery (%) below which `battery_low` is raised for this model; null when it does not
   * declare one (the caller falls back to `BATTERY_LOW_PERCENT`).
   * @param {string|undefined} deviceModel
   * @returns {number|null}
   */
  static lowBatteryOf(deviceModel) {
    return models[deviceModel]?.low_battery ?? null;
  }

  static platformOf(deviceModel) {
    const model = models[deviceModel];
    if (!model) return null;
    const genericKey = genericModelOf(model.vehicleType);
    const baseCam = models[genericKey]?.camera;
    const ownCam = model.camera;
    const camera = baseCam || ownCam ? { ...(baseCam ?? {}), ...(ownCam ?? {}) } : null;
    return {
      vehicleType: model.vehicleType,
      label: model.label ?? deviceModel,
      icon: model.icon ?? models[genericKey]?.icon ?? null,
      model3d: model3dOf(deviceModel) ?? model3dOf(genericKey),
      ...(camera ? { camera } : {}),
    };
  }

  /** Absolute path of the 3D model file the model keeps in its folder, or null (see model3dOf). */
  static assetPathOf(deviceModel) {
    return Object.hasOwn(assets, deviceModel) ? assets[deviceModel] : null;
  }
}
