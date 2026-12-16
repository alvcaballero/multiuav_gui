// Startup seeding of built-in (factory) element types from `config/element-types/<key>/type.yaml`.
// Insert-only by `key`: an existing row is NEVER overwritten so edits made through the UI
// (such as renaming a type) survive restarts. Asset files (icon, model, definition) are read
// from disk on every request, so updates to them take effect automatically.
import { validateElementType } from '../../schemas/zod/markers.js';
import {
  BUILTIN_ELEMENT_TYPES_DIR,
  USER_ELEMENT_TYPES_DIR,
  readBuiltinTypes,
  getAssetPath,
} from './elementTypeStore.js';

export async function seedBuiltinElementTypes(
  sequelize,
  logger,
  { builtinDir = BUILTIN_ELEMENT_TYPES_DIR, userDir = USER_ELEMENT_TYPES_DIR } = {}
) {
  const ElementType = sequelize.models.ElementType;
  if (!ElementType) return { inserted: [], problems: [] };

  const { types, problems } = readBuiltinTypes({ builtinDir, userDir });
  for (const problem of problems) {
    logger.warn(`Element type catalog (${problem.path.join('.')}): ${problem.message}`);
  }

  const inserted = [];
  for (const [key, raw] of Object.entries(types)) {
    const existing = await ElementType.findOne({ where: { key } });
    if (existing) continue;

    const parsed = validateElementType({ ...raw, key, isCustom: false });
    if (!parsed.success) {
      const message = `invalid type.yaml: ${parsed.error.message}`;
      problems.push({ path: [key], message });
      logger.error(`Element type catalog (${key}): ${message}`);
      continue;
    }

    const { name, description, color, attributes } = parsed.data;
    // Guard against a user type that already took the same normalized name.
    const nameCollision = await ElementType.findOne({ where: { name } });
    if (nameCollision) {
      const message = `cannot seed built-in '${key}': name '${name}' is already used by type #${nameCollision.id} ('${nameCollision.key}')`;
      problems.push({ path: [key], message });
      logger.warn(`Element type catalog (${key}): ${message}`);
      continue;
    }

    const created = await ElementType.create({
      key,
      name,
      description: description || '',
      icon: null,
      model3d: null,
      definitionYaml: null,
      color: color ?? null,
      isCustom: false,
      attributes: attributes ?? null,
    });

    const assetOpts = { isCustom: false, builtinDir, userDir };
    const updates = {};
    if (getAssetPath(key, 'icon', assetOpts)) updates.icon = `/api/markers/types/${created.id}/icon`;
    if (getAssetPath(key, 'model', assetOpts)) updates.model3d = `/api/markers/types/${created.id}/model`;
    if (getAssetPath(key, 'definition', assetOpts)) {
      updates.definitionYaml = `/api/markers/types/${created.id}/definition`;
    }
    if (Object.keys(updates).length > 0) {
      await created.update(updates);
    }

    inserted.push(key);
  }

  if (inserted.length) {
    logger.info(`Seeded ${inserted.length} built-in element type(s): ${inserted.join(', ')}`);
  }

  return { inserted, problems };
}
