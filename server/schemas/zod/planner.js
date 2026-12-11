import { z } from 'zod';

// Shape of config/planning/planners.yaml: the planners the GCS can ask for a mission
// (docs/decisions/planner-api.md). Strict like the interfaces and device models: a typo is an error, not a
// planner that quietly never matches.

const key = z.string().regex(/^[A-Za-z0-9_-]+$/);
const names = z.array(z.string()).default([]);

// What every device must be for this planner. [] = no requirement (same reading as planningRequirements.js).
const requirements = z.object({ vehicleTypes: names, capabilities: names }).strict();

// One mission `case` the planner knows how to plan. `targetTypes` is the `type` of the mission types it takes
// for that case ('any' = all); vehicleTypes / capabilities narrow `requirements` for this case only.
const caseEntry = z
  .object({
    case: z.number().int().nonnegative(),
    targetTypes: z.array(z.string()).optional(),
    vehicleTypes: z.array(z.string()).optional(),
    capabilities: z.array(z.string()).optional(),
  })
  .strict();

export const plannerManifestSchema = z
  .object({
    cases: z.array(caseEntry).min(1),
    requirements: requirements.default({}),
  })
  .strict();

// Protocols the GCS can speak. `smart-flies`: the legacy /mission_request + /get_plan of
// Smart-Flies-MUAVPlanner, which cannot describe itself, so its manifest is declared here.
// `builtin`: the nearest-neighbour planner inside the GCS (models/planners/builtin/). It has no url and its
// manifest is fixed in code, so neither can be written here.
export const PLANNER_PROTOCOL = Object.freeze({ SMART_FLIES: 'smart-flies', BUILTIN: 'builtin' });

const plannerEntry = z
  .object({
    id: key,
    label: z.string().optional(),
    url: z.string().url().optional(),
    protocol: z.enum(Object.values(PLANNER_PROTOCOL)),
    default: z.boolean().default(false),
    timeoutS: z.number().positive().default(120), // how long the GCS waits for a plan
    headers: z.record(z.string()).optional(), // sent on every call (a token, say)
    manifest: plannerManifestSchema.optional(),
  })
  .strict()
  .superRefine((planner, ctx) => {
    const issue = (path, message) => ctx.addIssue({ code: z.ZodIssueCode.custom, path: [path], message });
    if (planner.protocol === PLANNER_PROTOCOL.BUILTIN) {
      if (planner.url) issue('url', `protocol '${planner.protocol}' runs inside the GCS: it has no url`);
      if (planner.manifest)
        issue('manifest', `the manifest of '${planner.protocol}' is fixed in code, do not declare it`);
      return;
    }
    if (!planner.url) issue('url', `protocol '${planner.protocol}' needs the url where it listens`);
    if (planner.protocol === PLANNER_PROTOCOL.SMART_FLIES && !planner.manifest) {
      issue('manifest', `protocol '${planner.protocol}' cannot describe itself: declare its manifest`);
    }
  });

export const plannersFileSchema = z
  .object({ planners: z.array(plannerEntry).default([]) })
  .strict()
  .superRefine(({ planners }, ctx) => {
    const seen = new Set();
    planners.forEach((planner, i) => {
      if (seen.has(planner.id)) {
        ctx.addIssue({
          code: z.ZodIssueCode.custom,
          path: ['planners', i, 'id'],
          message: `duplicate id '${planner.id}'`,
        });
      }
      seen.add(planner.id);
    });
    const defaults = planners.filter((p) => p.default);
    if (defaults.length > 1) {
      ctx.addIssue({
        code: z.ZodIssueCode.custom,
        path: ['planners'],
        message: `only one planner can be the default (found ${defaults.map((p) => p.id).join(', ')})`,
      });
    }
  });
