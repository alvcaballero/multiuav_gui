// Filesystem storage for the element type catalog. Two places, same `<key>/` layout
// (mirroring models/deviceModels/deviceModelStore.js):
//
//   config/element-types/<key>/   built-in (factory) types, tracked by git (type.yaml + assets)
//   data/element-types/<key>/     user (custom) types, gitignored (assets only; metadata in DB)
//
// The folder name is the immutable `key` (never the autoincrement DB `id`, never renamed when
// `name` changes). If the same key appears in both places, startup reports it and built-in wins.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseDocument, stringify } from 'yaml';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

export const BUILTIN_ELEMENT_TYPES_DIR = path.resolve(__dirname, '../../config/element-types');
export const USER_ELEMENT_TYPES_DIR = path.resolve(__dirname, '../../data/element-types');

export const TYPE_FILE = 'type.yaml';
export const ASSET_EXTS = {
  icon: ['png', 'svg', 'jpg'],
  model: ['glb', 'gltf'],
  definition: ['yaml', 'yml'],
};

export const KEY_PATTERN = /^[a-z0-9]+(?:-[a-z0-9]+)*$/;

export function isElementTypeKey(key) {
  return typeof key === 'string' && KEY_PATTERN.test(key);
}

export function slugify(name) {
  const slug = String(name ?? '')
    .toLowerCase()
    .normalize('NFD')
    .replace(/[\u0300-\u036f]/g, '') // strip accents (á -> a)
    .replace(/[^a-z0-9]+/g, '-')
    .replace(/^-+|-+$/g, '');
  return slug || 'element';
}

/**
 * Picks a unique key starting from `baseSlug` against `existingKeys` (Set or Iterable).
 * Returns `baseSlug` if free, else `${baseSlug}-2`, `${baseSlug}-3`, ...
 */
export function uniqueKey(baseSlug, existingKeys) {
  const taken = existingKeys instanceof Set ? existingKeys : new Set(existingKeys);
  const base = slugify(baseSlug);
  if (!taken.has(base)) return base;
  let n = 2;
  while (taken.has(`${base}-${n}`)) n += 1;
  return `${base}-${n}`;
}

export function listDirKeys(dir) {
  if (!fs.existsSync(dir)) return new Set();
  const entries = fs.readdirSync(dir, { withFileTypes: true });
  return new Set(entries.filter((e) => e.isDirectory()).map((e) => e.name));
}

/**
 * Reads every built-in element type from `builtinDir` (`<key>/type.yaml`) and flags any key
 * duplicated in `userDir` (built-in wins).
 * @returns {{ types: Record<string, object>, problems: { path: string[], message: string }[] }}
 */
export function readBuiltinTypes({
  builtinDir = BUILTIN_ELEMENT_TYPES_DIR,
  userDir = USER_ELEMENT_TYPES_DIR,
} = {}) {
  const types = {};
  const problems = [];

  if (!fs.existsSync(builtinDir)) {
    return { types, problems };
  }

  const entries = fs
    .readdirSync(builtinDir, { withFileTypes: true })
    .filter((entry) => entry.isDirectory())
    .sort((a, b) => a.name.localeCompare(b.name));

  for (const { name: key } of entries) {
    if (!isElementTypeKey(key)) {
      problems.push({
        path: [key],
        message: `folder '${key}' is not a valid element type key (${KEY_PATTERN})`,
      });
      continue;
    }
    const typeFile = path.join(builtinDir, key, TYPE_FILE);
    if (!fs.existsSync(typeFile)) {
      problems.push({ path: [key], message: `folder '${key}' has no ${TYPE_FILE}` });
      continue;
    }
    const doc = parseDocument(fs.readFileSync(typeFile, 'utf8'));
    if (doc.errors.length) {
      for (const err of doc.errors) {
        problems.push({ path: [key], message: `${key}/${TYPE_FILE}: ${err.message}` });
      }
      continue;
    }
    types[key] = doc.toJS() ?? {};
  }

  // Flag collisions between built-in and user folders: built-in wins.
  for (const userKey of listDirKeys(userDir)) {
    if (userKey in types) {
      problems.push({
        path: [userKey],
        message: `'${userKey}' exists in both built-in (${builtinDir}) and user (${userDir}) element-types: built-in wins`,
      });
    }
  }

  return { types, problems };
}

function findAssetInDir(dir, assetType) {
  const exts = ASSET_EXTS[assetType];
  if (!exts || !fs.existsSync(dir)) return null;
  for (const ext of exts) {
    const filePath = path.join(dir, `${assetType}.${ext}`);
    if (fs.existsSync(filePath)) return filePath;
  }
  return null;
}

/**
 * Resolves the on-disk path of an asset (`icon`, `model`, `definition`) for `key`.
 * When `isCustom` is omitted, checks built-in first (built-in wins), then user.
 */
export function getAssetPath(
  key,
  assetType,
  { isCustom, builtinDir = BUILTIN_ELEMENT_TYPES_DIR, userDir = USER_ELEMENT_TYPES_DIR } = {}
) {
  if (!key) return null;
  if (isCustom === false) {
    return findAssetInDir(path.join(builtinDir, key), assetType);
  }
  if (isCustom === true) {
    return findAssetInDir(path.join(userDir, key), assetType);
  }
  return (
    findAssetInDir(path.join(builtinDir, key), assetType) ??
    findAssetInDir(path.join(userDir, key), assetType)
  );
}

/**
 * Creates (if missing) and returns the asset directory for `key`.
 */
export function ensureAssetDir(
  key,
  isCustom,
  { builtinDir = BUILTIN_ELEMENT_TYPES_DIR, userDir = USER_ELEMENT_TYPES_DIR } = {}
) {
  const baseDir = isCustom ? userDir : builtinDir;
  const dir = path.join(baseDir, key);
  fs.mkdirSync(dir, { recursive: true });
  return dir;
}

/**
 * Copies asset files (`icon.*`, `model.*`, `definition.*`) from source type to destination type.
 * Never copies `type.yaml` (a duplicate is always a user type).
 * @returns {{ icon: boolean, model: boolean, definition: boolean }}
 */
export function copyAssets(
  srcKey,
  srcIsCustom,
  destKey,
  destIsCustom = true,
  { builtinDir = BUILTIN_ELEMENT_TYPES_DIR, userDir = USER_ELEMENT_TYPES_DIR } = {}
) {
  const copied = { icon: false, model: false, definition: false };
  const opts = { isCustom: srcIsCustom, builtinDir, userDir };
  let destDir = null;

  for (const assetType of Object.keys(ASSET_EXTS)) {
    const srcPath = getAssetPath(srcKey, assetType, opts);
    if (!srcPath) continue;
    if (!destDir) destDir = ensureAssetDir(destKey, destIsCustom, { builtinDir, userDir });
    fs.copyFileSync(srcPath, path.join(destDir, path.basename(srcPath)));
    copied[assetType] = true;
  }

  return copied;
}

/**
 * Deletes a user element type's asset directory. Never deletes a built-in directory.
 */
export function removeAssetDir(key, isCustom, { userDir = USER_ELEMENT_TYPES_DIR } = {}) {
  if (!key || !isCustom) return;
  fs.rmSync(path.join(userDir, key), { recursive: true, force: true });
}

export function serializeTypeYaml(typeData) {
  const doc = {
    name: typeData.name,
    description: typeData.description ?? '',
  };
  if (typeData.color != null) doc.color = typeData.color;
  if (typeData.attributes != null && Object.keys(typeData.attributes).length > 0) {
    doc.attributes = typeData.attributes;
  }
  return stringify(doc);
}

export function writeTypeYaml(key, typeData, { builtinDir = BUILTIN_ELEMENT_TYPES_DIR } = {}) {
  const dir = path.join(builtinDir, key);
  fs.mkdirSync(dir, { recursive: true });
  fs.writeFileSync(path.join(dir, TYPE_FILE), serializeTypeYaml(typeData), 'utf8');
}
