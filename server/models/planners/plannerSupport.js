import { requirementMismatch } from '../planningRequirements.js';

// What a planner can plan, against what a mission type asks (docs/decisions/planner-api.md). Pure: the registry
// selects with it, decodeMissionRequest filters devices with it, the boot checks the manifests with it.

/** @typedef {{ id?: number, name?: string, case: number, type?: string }} MissionTypeInfo */

/**
 * Why `manifest` cannot plan `missionType`, or null. A planner with no manifest declares no limits.
 * A mission type is planned when its `case` is listed and, if that entry names `targetTypes`, its `type` is
 * among them (`any` = every type): one `case` can cover mission types whose targets differ in shape.
 * @param {{ cases: object[] }|undefined} manifest
 * @param {MissionTypeInfo} missionType
 */
export function plannerMismatch(manifest, missionType) {
  if (!manifest) return null;
  const entry = manifest.cases.find((c) => c.case === missionType.case);
  if (!entry) return `it does not plan case ${missionType.case}`;
  const { targetTypes } = entry;
  if (targetTypes && !targetTypes.includes('any') && !targetTypes.includes(missionType.type)) {
    return `it does not take '${missionType.type}' targets for case ${missionType.case}`;
  }
  return null;
}

/**
 * What EVERY device must be for this planner on this mission type: the manifest's `requirements`, narrowed by
 * the entry of the case (vehicle types replace the list, capabilities add up). Same shape as planningRequirements.
 * @returns {{ vehicleTypes: string[], capabilities: string[] }} [] = no requirement
 */
export function plannerRequirements(manifest, missionType) {
  const base = manifest?.requirements ?? {};
  const entry = manifest?.cases?.find((c) => c.case === missionType.case);
  return {
    vehicleTypes: entry?.vehicleTypes?.length ? entry.vehicleTypes : (base.vehicleTypes ?? []),
    capabilities: [...new Set([...(base.capabilities ?? []), ...(entry?.capabilities ?? [])])],
  };
}

/**
 * Why a device cannot be sent to `planner` for `missionType`, or null: first what the mission type needs of it,
 * then what the planner needs of it. A device is a candidate only when it passes both.
 * @param {object} args
 * @param {object} args.vehicle deviceModelsModel.planningProfileOf(device)
 * @param {{ vehicleTypes: string[], capabilities: string[] }} args.missionRequirements planningRequirements.requirementsOf
 * @param {{ id: string, manifest?: object }} args.planner
 * @param {MissionTypeInfo} args.missionType
 */
export function deviceMismatch({ vehicle, missionRequirements, planner, missionType }) {
  return (
    requirementMismatch(missionRequirements, vehicle) ??
    requirementMismatch(plannerRequirements(planner.manifest, missionType), vehicle, `planner ${planner.id}`)
  );
}

/**
 * What is wrong in a manifest: an unknown vehicle type or capability would leave the planner with no device
 * and no error, and a case entry can only NARROW the planner's vehicle types.
 * @param {{ vehicleTypes: string[], capabilityNames: string[] }} catalogs the known names
 * @returns {string[]}
 */
export function manifestProblems(manifest, { vehicleTypes, capabilityNames }) {
  if (!manifest) return [];
  const problems = [];
  const check = (where, types = [], capabilities = []) => {
    for (const type of types)
      if (!vehicleTypes.includes(type)) problems.push(`${where}: unknown vehicle type '${type}'`);
    for (const name of capabilities)
      if (!capabilityNames.includes(name)) problems.push(`${where}: unknown capability '${name}'`);
  };
  const base = manifest.requirements ?? {};
  check('requirements', base.vehicleTypes, base.capabilities);
  for (const entry of manifest.cases) {
    const where = `case ${entry.case}`;
    check(where, entry.vehicleTypes, entry.capabilities);
    const outside = (entry.vehicleTypes ?? []).filter(
      (type) => base.vehicleTypes?.length && !base.vehicleTypes.includes(type)
    );
    for (const type of outside)
      problems.push(`${where}: vehicle type '${type}' is outside the planner's requirements (a case can only narrow)`);
  }
  return problems;
}

const SCALARS = ['type', 'default', 'unit', 'min', 'max', 'step'];

/** A catalog definition (param, waypoint param or action payload) reduced to what a planner needs to respect it. */
function leanDef(def) {
  const out = {};
  for (const key of SCALARS) if (def[key] != null) out[key] = def[key];
  if (Array.isArray(def.options)) out.options = def.options.map((option) => option.value);
  return out;
}

/**
 * The mission profile of a device, as a planner receives it: the keys its mission may carry (`params` of the route,
 * `actions` and `waypointParams` of a waypoint) with their type and range, none of the labels the UI uses.
 * The contract: a plan may only use these keys (missionValidator refuses the rest).
 * @param {{ params: object, actions: object, waypointParams: object }|undefined} profile categoryModel.missionProfile
 * @returns {{ params: object, actions: object, waypointParams: object }|undefined}
 */
export function leanMissionProfile(profile) {
  if (!profile) return undefined;
  const lean = (defs) => Object.fromEntries(Object.entries(defs ?? {}).map(([key, def]) => [key, leanDef(def)]));
  return {
    params: lean(profile.params),
    actions: Object.fromEntries(
      Object.entries(profile.actions ?? {}).map(([name, action]) => [
        name,
        action.payload ? leanDef(action.payload) : {},
      ])
    ),
    waypointParams: lean(profile.waypointParams),
  };
}
