// Files of the device model catalog. A model is EITHER a flat `<key>.yaml` (no assets) OR a folder `<key>/`
// holding its `model.yaml` and its assets, the way an element type keeps its icon and model next to each other
// (server/data/element-types/). Two places, the same layout:
//
//   config/devices/device_models/x500.yaml          a model with nothing else
//   config/devices/device_models/x500/model.yaml    the same, with its 3D model (model.glb), tracked by git
//   data/device-models/a36_aerosub/model.yaml       a vehicle that is NOT for the repo: data/ is ignored by git,
//   data/device-models/a36_aerosub/model.glb        so nothing of it can be committed by mistake
//
// The folder name is the key, so the file system keeps keys unique within one place; across the two, the repo's
// wins and the repeat is reported. Without the private folder the model does not exist in that installation.
// IO only: what a model must contain is deviceModelCatalog.js.
import { existsSync, mkdirSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { parseDocument } from 'yaml';
import { INTERFACE_KEY, isInterfaceKey, readInterfaceDir } from '../interfaces/interfaceStore.js';

export const MODEL_FILE = 'model.yaml';
export const MODEL_3D_FILE = 'model.glb';

/**
 * Every model of `dir`, flat or folder.
 * @returns {{ raw: Record<string, object>, assets: Record<string, string>, problems: {path: string[], message: string}[] }}
 *   `assets`: key → absolute path of its 3D model, for the keys that have one
 */
export function readDeviceModelDir(dir) {
  const { raw, problems } = readInterfaceDir(dir);
  const assets = {};
  let entries;
  try {
    entries = readdirSync(dir, { withFileTypes: true }).filter((entry) => entry.isDirectory());
  } catch {
    return { raw, assets, problems }; // readInterfaceDir already said it
  }
  for (const { name: key } of entries.sort((a, b) => a.name.localeCompare(b.name))) {
    if (!isInterfaceKey(key)) {
      problems.push({ path: [key], message: `folder '${key}' is not named after a valid key (${INTERFACE_KEY})` });
      continue;
    }
    const folder = path.join(dir, key);
    const modelFile = path.join(folder, MODEL_FILE);
    if (!existsSync(modelFile)) {
      problems.push({ path: [key], message: `folder '${key}' has no ${MODEL_FILE}` });
      continue;
    }
    if (key in raw) {
      problems.push({ path: [key], message: `'${key}' is both ${key}.yaml and a folder: keep one` });
      continue;
    }
    const doc = parseDocument(readFileSync(modelFile, 'utf8'));
    if (doc.errors.length) {
      for (const err of doc.errors) problems.push({ path: [key], message: `${key}/${MODEL_FILE}: ${err.message}` });
      continue;
    }
    raw[key] = doc.toJS() ?? {};
    const asset = path.join(folder, MODEL_3D_FILE);
    if (existsSync(asset)) assets[key] = asset;
  }
  return { raw, assets, problems };
}

/**
 * The models of several places, the first one the repo's. A place that does not exist is fine (the private one
 * is empty in most installations), but the first must be there. A key already read from an earlier place is
 * reported and the earlier one stays: `data/` never replaces a model of the repo.
 */
export function readDeviceModelDirs(dirs) {
  const out = { raw: {}, assets: {}, problems: [] };
  dirs.forEach((dir, index) => {
    if (index > 0 && !existsSync(dir)) return;
    const { raw, assets, problems } = readDeviceModelDir(dir);
    out.problems.push(...problems);
    for (const key of Object.keys(raw)) {
      if (key in out.raw) {
        out.problems.push({ path: [key], message: `'${key}' is in ${dir} and in an earlier place: the earlier one stays` });
        continue;
      }
      out.raw[key] = raw[key];
      if (key in assets) out.assets[key] = assets[key];
    }
  });
  return out;
}

/** Reads the raw YAML text of `key` from the first directory that holds it, or null. */
export function readRawDeviceModelText(dirs, key) {
  if (!isInterfaceKey(key)) return null;
  for (const dir of dirs) {
    const folderFile = path.join(dir, key, MODEL_FILE);
    if (existsSync(folderFile)) return readFileSync(folderFile, 'utf8');
    const flatFile = path.join(dir, `${key}.yaml`);
    if (existsSync(flatFile)) return readFileSync(flatFile, 'utf8');
  }
  return null;
}

/** Writes a user device model into `<userDir>/<key>/model.yaml` (+ optional `model.glb`). */
export function writeUserDeviceModel(userDir, key, { yamlText, glbBuffer = null }) {
  if (!isInterfaceKey(key)) throw new Error(`invalid device model key '${key}'`);
  const flatFile = path.join(userDir, `${key}.yaml`);
  if (existsSync(flatFile)) rmSync(flatFile, { force: true });
  const folder = path.join(userDir, key);
  mkdirSync(folder, { recursive: true });
  writeFileSync(path.join(folder, MODEL_FILE), yamlText, 'utf8');
  if (glbBuffer) {
    writeFileSync(path.join(folder, MODEL_3D_FILE), glbBuffer);
  }
}

/** Deletes a user device model (folder or flat file) from `userDir`. */
export function deleteUserDeviceModel(userDir, key) {
  if (!isInterfaceKey(key)) throw new Error(`invalid device model key '${key}'`);
  const folder = path.join(userDir, key);
  if (existsSync(folder)) rmSync(folder, { recursive: true, force: true });
  const flatFile = path.join(userDir, `${key}.yaml`);
  if (existsSync(flatFile)) rmSync(flatFile, { force: true });
}
