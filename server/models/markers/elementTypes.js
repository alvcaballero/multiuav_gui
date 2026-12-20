import fs from 'fs';
import { parse } from 'yaml';
import sequelize from '../../common/sequelize.js';
import { normalizeTypeName } from '../../schemas/zod/markers.js';
import { ElementTypesEditBuiltin } from '../../config/config.js';
import {
  BUILTIN_ELEMENT_TYPES_DIR,
  USER_ELEMENT_TYPES_DIR,
  slugify,
  uniqueKey,
  listDirKeys,
  getAssetPath as storeGetAssetPath,
  ensureAssetDir as storeEnsureAssetDir,
  copyAssets as storeCopyAssets,
  removeAssetDir as storeRemoveAssetDir,
  writeTypeYaml,
} from './elementTypeStore.js';

export class ElementTypeError extends Error {
  constructor(message, { code, status = 400 } = {}) {
    super(message);
    this.name = 'ElementTypeError';
    this.code = code;
    this.status = status;
  }
}

// A type's stored semantic/parametric model file carries its adjustable
// state in one of two shapes, depending on which generation produced it:
//   - wtsem-type/0.2, key `state_defaults`: flat {key: scalar}, e.g.
//     `nacelle_heading_deg: 240`.
//   - insem/0.2, key `state`: {key: scalar} OR {key: {value, unit?, limits?,
//     description?, ...}} — the two forms are MIXED within the same file
//     (see goliath_crane.insem.yaml's `operational_status: parked` sitting
//     alongside fully-structured entries), so each entry is inspected on its
//     own, not assumed uniform.
// Either way this maps to our ParameterDefSchema shape. Data type is
// inferred from the JS type of the default value — neither source format
// carries an enum option list, so a string value never becomes dataType
// 'enum' here, only a human editing parameterDefs in the DB can add that.
function humanizeKey(key) {
  return key.replace(/_/g, ' ').replace(/^./, (c) => c.toUpperCase());
}

function dataTypeOf(value) {
  return typeof value === 'number' ? 'number' : typeof value === 'boolean' ? 'boolean' : 'string';
}

function isStructuredStateEntry(entry) {
  return entry !== null && typeof entry === 'object' && !Array.isArray(entry) && 'value' in entry;
}

function stateToParameterDefs(state) {
  if (!state || typeof state !== 'object') return undefined;
  return Object.entries(state).map(([key, entry]) => {
    if (isStructuredStateEntry(entry)) {
      const def = {
        key,
        label: humanizeKey(key),
        dataType: dataTypeOf(entry.value),
        default: entry.value,
      };
      if (typeof entry.unit === 'string' && entry.unit.trim()) def.unit = entry.unit.trim();
      if (typeof entry.description === 'string' && entry.description.trim()) def.description = entry.description;
      if (Array.isArray(entry.limits) && entry.limits.length === 2) {
        const [min, max] = entry.limits;
        if (typeof min === 'number') def.min = min;
        if (typeof max === 'number') def.max = max;
      }
      return def;
    }
    return { key, label: humanizeKey(key), dataType: dataTypeOf(entry), default: entry };
  });
}

function resolveKeyAndCustom(typeOrKey) {
  if (typeOrKey && typeof typeOrKey === 'object') {
    return { key: typeOrKey.key ?? null, isCustom: typeOrKey.isCustom };
  }
  return { key: typeOrKey ? String(typeOrKey) : null, isCustom: undefined };
}

// Parses this type's stored definition file (if any) and derives
// parameterDefs from its `state` (insem/0.2) or `state_defaults`
// (wtsem-type/0.2). Never throws — a missing/unparseable file just means
// there's nothing to derive.
function parameterDefsFromFile(filePath) {
  if (!filePath) return undefined;
  try {
    // merge: true — some definition files (e.g. windTurbine's blade_A/B/C)
    // use YAML merge keys elsewhere in the document; parsing consistently
    // with definitionResolver.js avoids surprises if `state`/`parameters`
    // ever end up behind one too.
    const parsed = parse(fs.readFileSync(filePath, 'utf8'), { merge: true });
    return stateToParameterDefs(parsed?.state ?? parsed?.state_defaults);
  } catch {
    return undefined;
  }
}

// The effective parameterDefs for a type: the DB copy (`attributes.
// parameterDefs`, authored via the form-builder) when present, else derived
// from the type's stored definition.yaml file, else undefined. Never writes
// anything back — this is a read-only, computed view, not a migration.
export function resolveEffectiveParameterDefs(type, opts) {
  const dbDefs = type?.attributes?.parameterDefs;
  // An empty array counts as "nothing defined yet", same as null/undefined —
  // otherwise a type saved once before it had any parameters (empty list)
  // would be stuck ignoring its definition file forever.
  if (dbDefs && dbDefs.length > 0) return dbDefs;
  if (!type?.key) return undefined;
  const filePath = storeGetAssetPath(type.key, 'definition', { isCustom: type.isCustom, ...opts });
  return parameterDefsFromFile(filePath);
}

async function allocateUniqueKey(name, db, { builtinDir, userDir }) {
  const rows = await db.models.ElementType.findAll({ attributes: ['key'], raw: true });
  const taken = new Set([
    ...rows.map((r) => r.key),
    ...listDirKeys(builtinDir),
    ...listDirKeys(userDir),
  ]);
  return uniqueKey(slugify(name), taken);
}

async function assertUniqueName(name, db, excludeId = null) {
  const existing = await db.models.ElementType.findOne({ where: { name } });
  if (existing && existing.id !== excludeId) {
    throw new ElementTypeError(`Element type name "${name}" already exists`, {
      code: 'DUPLICATE_NAME',
      status: 409,
    });
  }
}

export function createElementTypesModel({
  db = sequelize,
  builtinDir = BUILTIN_ELEMENT_TYPES_DIR,
  userDir = USER_ELEMENT_TYPES_DIR,
  editBuiltin = ElementTypesEditBuiltin,
} = {}) {
  const storeOpts = { builtinDir, userDir };

  // A factory type lives in a folder tracked by git: editing it from the UI (its type.yaml, its icon, model or
  // definition) rewrites that folder. Allowed in development, refused where `editBuiltin` is off (production). The
  // user's own types are always editable, and duplicating a factory type is the way to change one.
  const isEditable = (type) => Boolean(type.isCustom) || editBuiltin;
  const assertEditable = (type) => {
    if (isEditable(type)) return;
    throw new ElementTypeError(
      `Built-in element type "${type.name}" cannot be edited here: duplicate it and edit the copy`,
      { code: 'BUILTIN_EDIT_FORBIDDEN', status: 403 }
    );
  };

  const model = {
    // Merges in file-derived parameterDefs when the DB copy is empty — used by
    // every consumer that RESOLVES a type for actual use (rendering, item
    // creation/validation). getById() deliberately does NOT do this merge: it
    // backs the type editor's own fetch, and round-tripping a derived value
    // back through a save would silently persist it as if hand-authored,
    // permanently defeating the "file is a fallback, not a default" contract.
    async getAll() {
      const types = await db.models.ElementType.findAll();
      return types.map((type) => {
        const plain = type.get({ plain: true });
        if (!plain.attributes?.parameterDefs?.length) {
          const derived = parameterDefsFromFile(model.getAssetPath(plain, 'definition'));
          if (derived) plain.attributes = { ...(plain.attributes || {}), parameterDefs: derived };
        }
        plain.editable = isEditable(plain); // computed, never stored: the UI greys out what the server would refuse
        return plain;
      });
    },

    /**
     * For a route to refuse BEFORE a file upload touches disk (multer writes as a side effect of its middleware).
     * @returns the type, or null when there is none; throws ElementTypeError 403 when it cannot be edited
     */
    async assertEditableById(id) {
      const type = await db.models.ElementType.findByPk(id);
      if (type) assertEditable(type);
      return type;
    },

    async getById(id) {
      return await db.models.ElementType.findOne({ where: { id } });
    },

    async create(elementType) {
      // `id` (autoincrement) and `key` (slug) are always assigned by the server.
      const { name, description, icon, model3d, definitionYaml, color, isCustom, attributes } = elementType;
      const normalizedName = normalizeTypeName(name);
      if (!normalizedName) {
        throw new ElementTypeError('name must not be empty', { code: 'INVALID_NAME', status: 400 });
      }
      await assertUniqueName(normalizedName, db);
      const key = await allocateUniqueKey(normalizedName, db, storeOpts);

      return await db.models.ElementType.create({
        key,
        name: normalizedName,
        description: description || '',
        icon: icon ?? null,
        model3d: model3d ?? null,
        definitionYaml: definitionYaml ?? null,
        color: color ?? null,
        isCustom: isCustom ?? true,
        attributes: attributes ?? null,
      });
    },

    async update(id, elementType) {
      const { name, description, icon, model3d, definitionYaml, color, attributes } = elementType;
      const myType = await db.models.ElementType.findOne({ where: { id } });
      if (!myType) {
        return null;
      }
      assertEditable(myType);
      if (name !== undefined) {
        const normalizedName = normalizeTypeName(name);
        if (!normalizedName) {
          throw new ElementTypeError('name must not be empty', { code: 'INVALID_NAME', status: 400 });
        }
        if (normalizedName !== myType.name) {
          await assertUniqueName(normalizedName, db, myType.id);
          myType.name = normalizedName;
        }
      }
      if (description !== undefined) myType.description = description;
      if (icon !== undefined) myType.icon = icon;
      if (model3d !== undefined) myType.model3d = model3d;
      if (definitionYaml !== undefined) myType.definitionYaml = definitionYaml;
      if (color !== undefined) myType.color = color;
      if (attributes !== undefined) myType.attributes = attributes;
      await myType.save();

      // In development (option A), editing a built-in type writes back to its
      // git-tracked `config/element-types/<key>/type.yaml` so changes show up in git.
      if (!myType.isCustom) {
        writeTypeYaml(
          myType.key,
          {
            name: myType.name,
            description: myType.description,
            color: myType.color,
            attributes: myType.attributes,
          },
          { builtinDir }
        );
      }

      return myType;
    },

    async delete(id) {
      const myType = await db.models.ElementType.findOne({ where: { id } });
      if (!myType) return 0;
      if (!myType.isCustom) {
        throw new ElementTypeError(`Built-in element type "${myType.name}" cannot be deleted`, {
          code: 'BUILTIN_DELETE_FORBIDDEN',
          status: 409,
        });
      }
      const deleted = await db.models.ElementType.destroy({ where: { id } });
      if (deleted > 0) {
        storeRemoveAssetDir(myType.key, true, { userDir });
      }
      return deleted;
    },

    async duplicate(id, { name }) {
      const source = await db.models.ElementType.findOne({ where: { id } });
      if (!source) return null;

      const normalizedName = normalizeTypeName(name);
      if (!normalizedName) {
        throw new ElementTypeError('name must not be empty', { code: 'INVALID_NAME', status: 400 });
      }
      await assertUniqueName(normalizedName, db);
      const newKey = await allocateUniqueKey(normalizedName, db, storeOpts);

      const attributes = source.attributes != null ? structuredClone(source.attributes) : null;
      const created = await db.models.ElementType.create({
        key: newKey,
        name: normalizedName,
        description: source.description || '',
        icon: null,
        model3d: null,
        definitionYaml: null,
        color: source.color ?? null,
        isCustom: true,
        attributes,
      });

      const copied = storeCopyAssets(source.key, Boolean(source.isCustom), newKey, true, storeOpts);
      const updates = {};
      if (copied.icon) updates.icon = `/api/markers/types/${created.id}/icon`;
      if (copied.model) updates.model3d = `/api/markers/types/${created.id}/model`;
      if (copied.definition) updates.definitionYaml = `/api/markers/types/${created.id}/definition`;
      if (Object.keys(updates).length > 0) {
        await created.update(updates);
      }

      return created;
    },

    // ─── Assets (icon/model/definition files) ──────────────────────────────────

    getAssetPath(typeOrKey, assetType) {
      const { key, isCustom } = resolveKeyAndCustom(typeOrKey);
      return storeGetAssetPath(key, assetType, { isCustom, ...storeOpts });
    },

    async getAssetPathById(id, assetType) {
      const type = await db.models.ElementType.findByPk(id);
      if (!type) return null;
      return model.getAssetPath(type, assetType);
    },

    async ensureAssetDir(idOrType) {
      const type =
        idOrType && typeof idOrType === 'object'
          ? idOrType
          : await db.models.ElementType.findByPk(idOrType);
      if (!type?.key) return null;
      assertEditable(type);
      return storeEnsureAssetDir(type.key, Boolean(type.isCustom), storeOpts);
    },
  };

  return model;
}

export const elementTypesModel = createElementTypesModel();
