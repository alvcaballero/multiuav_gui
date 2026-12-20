import multer from 'multer';
import path from 'path';
import fs from 'fs';
import { parse } from 'yaml';
import { elementTypesModel, ElementTypeError } from '../../models/markers/elementTypes.js';
import {
  resolveDefinitionModel,
  evaluateDefinition,
  isEvaluatedFormat,
  DefinitionResolveError,
} from '../../models/markers/definitionResolver.js';
import { validateElementType, validatePartialElementType, normalizeTypeName } from '../../schemas/zod/markers.js';
import { logger } from '../../common/logger.js';

function handleControllerError(res, error) {
  if (error instanceof ElementTypeError) {
    return res.status(error.status).json({ error: error.message, code: error.code });
  }
  if (error?.name === 'SequelizeUniqueConstraintError') {
    return res.status(409).json({ error: error.errors?.[0]?.message || 'Element type already exists' });
  }
  return res.status(500).json({ error: error.message });
}

const storage = multer.diskStorage({
  destination: async (req, file, cb) => {
    try {
      const dir = await elementTypesModel.ensureAssetDir(req.params.id);
      if (!dir) {
        return cb(new ElementTypeError('Tipo de elemento no encontrado', { code: 'NOT_FOUND', status: 404 }));
      }
      cb(null, dir);
    } catch (error) {
      cb(error);
    }
  },
  filename: (req, file, cb) => {
    const ext = path.extname(file.originalname);
    const assetType = req.assetType; // set by route handler
    cb(null, `${assetType}${ext}`);
  },
});

export const upload = multer({ storage });

// The definition upload needs to validate content BEFORE it touches disk —
// `upload` (diskStorage) writes the file as a side effect of the multer
// middleware itself, ahead of any route-handler code, so validating after
// that would mean the bad upload already clobbered a previously good file.
// Memory storage keeps the buffer in `req.file.buffer` until the controller
// explicitly writes it.
export const uploadDefinitionFile = multer({ storage: multer.memoryStorage() });

// Refuses an upload to a factory type BEFORE multer writes anything (see ELEMENT_TYPES_EDIT_BUILTIN). A type that does
// not exist passes: the handler downstream answers its 404.
export async function requireEditableType(req, res, next) {
  try {
    await elementTypesModel.assertEditableById(req.params.id);
    next();
  } catch (error) {
    handleControllerError(res, error);
  }
}

export function setIconAssetType(req, res, next) {
  req.assetType = 'icon';
  next();
}

export function setModelAssetType(req, res, next) {
  req.assetType = 'model';
  next();
}

export const elementTypesController = {
  async getAll(req, res) {
    try {
      const elementTypes = await elementTypesModel.getAll();
      res.json(elementTypes);
    } catch (error) {
      res.status(500).json({ error: error.message });
    }
  },

  async getById(req, res) {
    try {
      const { id } = req.params;
      const elementType = await elementTypesModel.getById(id);
      if (!elementType) {
        return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      }
      res.json(elementType);
    } catch (error) {
      res.status(500).json({ error: error.message });
    }
  },

  async create(req, res) {
    try {
      const result = validateElementType(req.body);
      if (!result.success) {
        return res.status(400).json({ error: result.error.message });
      }
      const elementType = await elementTypesModel.create(result.data);
      res.status(201).json(elementType);
    } catch (error) {
      handleControllerError(res, error);
    }
  },

  async update(req, res) {
    try {
      const { id } = req.params;
      const result = validatePartialElementType(req.body);
      if (!result.success) {
        return res.status(400).json({ error: result.error.message });
      }
      const elementType = await elementTypesModel.update(id, result.data);
      if (!elementType) {
        return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      }
      res.json(elementType);
    } catch (error) {
      handleControllerError(res, error);
    }
  },

  async delete(req, res) {
    try {
      const { id } = req.params;
      const affected = await elementTypesModel.delete(id);
      if (affected === 0) {
        return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      }
      res.json({ message: 'Tipo de elemento eliminado correctamente' });
    } catch (error) {
      handleControllerError(res, error);
    }
  },

  async duplicate(req, res) {
    try {
      const { id } = req.params;
      const name = normalizeTypeName(req.body?.name);
      if (!name) {
        return res.status(400).json({ error: 'name must not be empty' });
      }
      const created = await elementTypesModel.duplicate(id, { name });
      if (!created) {
        return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      }
      res.status(201).json(created);
    } catch (error) {
      handleControllerError(res, error);
    }
  },

  // ─── Assets (icon/model/definition) ────────────────────────────────────────

  async serveIcon(req, res) {
    const filePath = await elementTypesModel.getAssetPathById(req.params.id, 'icon');
    if (!filePath) return res.status(404).json({ error: 'Icon not found' });
    res.sendFile(filePath);
  },

  async serveModel(req, res) {
    const filePath = await elementTypesModel.getAssetPathById(req.params.id, 'model');
    if (!filePath) return res.status(404).json({ error: 'Model not found' });
    res.sendFile(filePath);
  },

  async serveDefinition(req, res) {
    const filePath = await elementTypesModel.getAssetPathById(req.params.id, 'definition');
    if (!filePath) return res.status(404).json({ error: 'Definition not found' });
    res.type('yaml').sendFile(filePath);
  },

  // The stored definition evaluated ONCE for its type (evaluateDefinition): every
  // expression a number, anchors expanded, the state left as linear forms for the
  // planner to resolve per instance. A stored file that does not evaluate is a 422:
  // the request is fine, the file is not.
  async serveEvaluatedDefinition(req, res) {
    try {
      const filePath = await elementTypesModel.getAssetPathById(req.params.id, 'definition');
      if (!filePath) return res.status(404).json({ error: 'Definition not found' });
      res.json(evaluateDefinition(fs.readFileSync(filePath, 'utf8')));
    } catch (error) {
      if (error instanceof DefinitionResolveError) {
        return res.status(422).json({ error: error.message, link: error.link, expression: error.expression });
      }
      logger.error('Error evaluating definition', { error: error.message });
      res.status(500).json({ error: error.message });
    }
  },

  // Dry run of serveEvaluatedDefinition on a definition that is not stored: `{content}`
  // in the body, the same evaluateDefinition, nothing saved. For whoever writes a
  // definition before uploading it (the modeler agent): the per-type rules (the state
  // only through the linear form, `format: insem/<v>`) are checked by the GCS itself.
  // 422 like the stored file: the request is fine, the definition is not.
  async evaluateDefinitionContent(req, res) {
    const content = req.body?.content;
    if (typeof content !== 'string' || !content.trim()) {
      return res.status(400).json({ error: 'Body must be {"content": "<definition YAML>"}' });
    }
    try {
      res.json(evaluateDefinition(content));
    } catch (error) {
      if (error instanceof DefinitionResolveError) {
        return res.status(422).json({ error: error.message, link: error.link, expression: error.expression });
      }
      logger.error('Error evaluating posted definition', { error: error.message });
      res.status(500).json({ error: error.message });
    }
  },

  // Resolves the definition file into a plain link tree (expressions already
  // evaluated) for the "Comprobar YAML" 3D comparison viewer. `content` in
  // the body, when present, is evaluated directly instead of the file on
  // disk — an unsaved edit in the client's YAML editor doesn't need to be
  // saved first to be checked. Numeric `overrides` temporarily replace YAML
  // state values for this preview only; they are never persisted.
  async resolveDefinition(req, res) {
    try {
      const { id } = req.params;
      const content = typeof req.body?.content === 'string' ? req.body.content : undefined;
      const overrides = req.body?.overrides;
      let target = id;
      if (content === undefined) {
        const type = await elementTypesModel.getById(id);
        if (!type) return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
        target = type;
      }
      const model = resolveDefinitionModel(target, content, overrides);
      if (!model) return res.status(404).json({ error: 'No definition file for this type' });
      res.json(model);
    } catch (error) {
      if (error instanceof DefinitionResolveError) {
        return res.status(400).json({ error: error.message, link: error.link, expression: error.expression });
      }
      logger.error('Error resolving definition model', { error: error.message });
      res.status(500).json({ error: error.message });
    }
  },

  async uploadIcon(req, res) {
    try {
      if (!req.file) return res.status(400).json({ error: 'No file uploaded' });
      const { id } = req.params;
      const elementType = await elementTypesModel.update(id, { icon: `/api/markers/types/${id}/icon` });
      if (!elementType) return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      res.json(elementType);
    } catch (error) {
      logger.error('Error uploading icon', { error: error.message });
      handleControllerError(res, error);
    }
  },

  async uploadModel(req, res) {
    try {
      if (!req.file) return res.status(400).json({ error: 'No file uploaded' });
      const { id } = req.params;
      const elementType = await elementTypesModel.update(id, { model3d: `/api/markers/types/${id}/model` });
      if (!elementType) return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      res.json(elementType);
    } catch (error) {
      logger.error('Error uploading model', { error: error.message });
      handleControllerError(res, error);
    }
  },

  async uploadDefinition(req, res) {
    try {
      if (!req.file) return res.status(400).json({ error: 'No file uploaded' });
      const content = req.file.buffer.toString('utf8');
      // Validate BEFORE writing anything — a rejected upload must leave any
      // previously stored definition untouched (see uploadDefinitionFile).
      let parsed;
      try {
        parsed = parse(content);
      } catch (parseError) {
        return res.status(400).json({ error: `Invalid YAML: ${parseError.message}` });
      }
      // What is stored is the source; the evaluated document is only ever served.
      if (isEvaluatedFormat(parsed?.format)) {
        return res.status(400).json({
          error: `This is an evaluated document (format ${parsed.format}): upload the source definition.yaml`,
        });
      }
      const { id } = req.params;
      const dir = await elementTypesModel.ensureAssetDir(id);
      if (!dir) return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      // Always stored as .yaml — clear a stale .yml sibling so getAssetPath
      // can't pick up an older extension after re-uploading with a new one.
      fs.rmSync(path.join(dir, 'definition.yml'), { force: true });
      fs.writeFileSync(path.join(dir, 'definition.yaml'), content);
      const elementType = await elementTypesModel.update(id, {
        definitionYaml: `/api/markers/types/${id}/definition`,
      });
      if (!elementType) return res.status(404).json({ error: 'Tipo de elemento no encontrado' });
      res.json(elementType);
    } catch (error) {
      logger.error('Error uploading definition', { error: error.message });
      handleControllerError(res, error);
    }
  },
};
