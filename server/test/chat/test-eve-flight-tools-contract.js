import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import { TOOL_APPROVAL_REQUIRED } from '../../config/config.js';

const LOCAL_ENV = join(dirname(fileURLToPath(import.meta.url)), '../../../infra/local.env');

/**
 * Where the eve repo (gcs_eevee_assistant) is on this machine. It is a separate checkout, not a
 * dependency, and WHERE it lives is not written in any versioned file (`multiuav_gcs/CLAUDE.md`,
 * rule 6): `EVE_DIR` from the environment, else from `infra/local.env` (gitignored, template
 * `infra/local.env.example`), the same variable `infra/tmuxinator/gcs-full.yml` reads.
 * @returns {?string}
 */
const eveDir = () => {
  if (process.env.EVE_DIR) return process.env.EVE_DIR;
  if (!existsSync(LOCAL_ENV)) return null;
  const line = readFileSync(LOCAL_ENV, 'utf8')
    .split('\n')
    .find((entry) => entry.startsWith('EVE_DIR='));
  return line ? line.slice('EVE_DIR='.length).trim() || null : null;
};

const EVE_DIR = eveDir();
const EVE_CONNECTION = EVE_DIR ? join(EVE_DIR, 'agents/assistant/agent/connections/multiuav-gcs.ts') : null;

// When the repo is not there the test says why instead of passing silently.
const skipReason = !EVE_DIR
  ? 'EVE_DIR is not set (environment or infra/local.env): cannot find the eve repo'
  : !existsSync(EVE_CONNECTION)
    ? `EVE_DIR=${EVE_DIR} has no ${EVE_CONNECTION}: fix EVE_DIR in infra/local.env`
    : false;

/**
 * Two lists decide which tools need a person: this server's `TOOL_APPROVAL_REQUIRED` (legacy chats)
 * and eve's `FLIGHT_CRITICAL_TOOLS` (eve chats). Nothing makes them one list, so a tool added to
 * one and not the other would fly with no gate on one of the two engines.
 *
 * The relation that must hold is containment, not equality: eve may gate MORE (it also lists
 * `send_command`, which its assistant cannot reach) but never fewer.
 */
describe('flight tools: this server and eve must agree on what needs approval', () => {
  it('every tool this server gates is also gated by eve', { skip: skipReason }, () => {
    const source = readFileSync(EVE_CONNECTION, 'utf8');
    const list = source.match(/FLIGHT_CRITICAL_TOOLS\s*=\s*\[([^\]]*)\]/);
    assert.ok(list, 'could not find FLIGHT_CRITICAL_TOOLS in the eve connection: update this test with its new shape');

    const eveTools = [...list[1].matchAll(/["']([^"']+)["']/g)].map((match) => match[1]);
    assert.ok(eveTools.length > 0);

    // eve matches by suffix (`endsWith`) because MCP tool names arrive prefixed with `multiuav-gcs__`.
    const ungated = TOOL_APPROVAL_REQUIRED.filter(
      (tool) => !eveTools.some((eveTool) => `multiuav-gcs__${tool}`.endsWith(eveTool))
    );
    assert.deepEqual(ungated, [], `gated here but NOT in eve: ${ungated.join(', ')}`);
  });
});
