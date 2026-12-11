/**
 * Which tools a turn may offer the model. Three different things used to be spelled with
 * `null` / `undefined` / `[]`, and `turnContext` read a `null` as "no override" (`??`), so asking
 * for every tool explicitly was impossible:
 *
 *   { mode: 'all' }                    every tool the server has
 *   { mode: 'none' }                   text only
 *   { mode: 'restricted', tools: [] }  only these
 *
 * What is STORED stays the old shape (agent frontmatter, `Chat.metadata`, the `resumeContext` of a
 * parked approval): `null`/`undefined` = nothing said, `[]` = none, an array = those. `normalize`
 * reads both, so nothing already in the DB changes meaning.
 */

export const TOOLS_MODE = Object.freeze({ ALL: 'all', NONE: 'none', RESTRICTED: 'restricted' });

export const allTools = () => ({ mode: TOOLS_MODE.ALL });
export const noTools = () => ({ mode: TOOLS_MODE.NONE });
export const onlyTools = (tools) => ({ mode: TOOLS_MODE.RESTRICTED, tools: [...tools] });

/**
 * @param {*} value - `{mode, tools}`, a legacy array, or nothing
 * @returns {{mode: string, tools?: string[]}}
 */
export function normalizeAllowedTools(value) {
  if (value === null || value === undefined) return allTools();
  if (Array.isArray(value)) return value.length === 0 ? noTools() : onlyTools(value);
  if (typeof value === 'object') {
    if (value.mode === TOOLS_MODE.ALL) return allTools();
    if (value.mode === TOOLS_MODE.NONE) return noTools();
    if (value.mode === TOOLS_MODE.RESTRICTED && Array.isArray(value.tools)) {
      return value.tools.length === 0 ? noTools() : onlyTools(value.tools);
    }
  }
  throw new TypeError(`allowedTools: expected {mode: 'all'|'none'|'restricted', tools}, an array or nothing`);
}

/**
 * Applies the selection to the tools the server offers.
 * @param {Array<{name: string}>} available
 * @returns {{tools: Array, unknown: string[]}} `unknown` = names that are not offered (a typo in an
 *   agent's frontmatter filters in silence otherwise: the model just never sees the tool)
 */
export function selectTools(available, allowed) {
  const selection = normalizeAllowedTools(allowed);
  if (selection.mode === TOOLS_MODE.ALL) return { tools: available, unknown: [] };
  if (selection.mode === TOOLS_MODE.NONE) return { tools: [], unknown: [] };
  const offered = new Set(available.map((tool) => tool.name));
  return {
    tools: available.filter((tool) => selection.tools.includes(tool.name)),
    unknown: selection.tools.filter((name) => !offered.has(name)),
  };
}

/** Human text for logs. */
export const describeAllowedTools = (allowed) => {
  const selection = normalizeAllowedTools(allowed);
  if (selection.mode === TOOLS_MODE.RESTRICTED) return selection.tools.join(', ');
  return selection.mode;
};
