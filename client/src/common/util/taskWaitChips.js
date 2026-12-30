// Unified "Depends on" chip helpers for the mission editor (`RouteRouteList.jsx`).
// Tasks (`depends_on: string[]`) and opt-in battery wait (`wait_for: { battery: number }`) stay separate on the wire,
// but the operator sees and edits them together in one compact Autocomplete field and collapsed task summary.
// Pure, with no React/MUI imports, so `server/test/client/` can run it directly.

export const BATTERY_CHIP_PREFIX = 'battery:';
export const DEFAULT_BATTERY_PRESETS = Object.freeze([60, 80, 90]);

const BATTERY_INPUT_RE = /^(?:(?:battery|bater[ií]a|bat)\s*(?:>=|≥|:)?\s*)?(\d+(?:\.\d+)?)\s*%?$/i;

export const isBatteryChip = (token) =>
  typeof token === 'string' && token.startsWith(BATTERY_CHIP_PREFIX);

export const batteryChipOf = (percent) => `${BATTERY_CHIP_PREFIX}${percent}`;

export const batteryPercentOfChip = (token) => {
  if (!isBatteryChip(token)) return null;
  const n = Number(token.slice(BATTERY_CHIP_PREFIX.length));
  return Number.isFinite(n) && n >= 0 && n <= 100 ? n : null;
};

/** Reads a route's opt-in battery wait % from `wait_for.battery` (or legacy `min_battery`), or null. */
export const waitForBatteryOfRoute = (route) => {
  const value = route?.wait_for?.battery ?? route?.min_battery;
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
};

/** Parses free-text input like "80", "80%", "Battery >= 75" into a 0..100 percentage, or null. */
export const parseBatteryInput = (raw) => {
  if (typeof raw !== 'string') return null;
  const match = BATTERY_INPUT_RE.exec(raw.trim());
  if (!match) return null;
  const value = Number(match[1]);
  return Number.isFinite(value) && value >= 0 && value <= 100 ? value : null;
};

export const formatBatteryChip = (percent) => `Battery ≥ ${percent}%`;

/**
 * What to do with text left in the field (Enter or leaving it), so it never stays there looking like it was applied.
 * `values` is the new chip list, or null to keep the current one; `rejected` = the text meant nothing.
 */
export const commitTypedWait = (typed, chips, allowedTaskIds) => {
  const text = typed.trim();
  if (!text) return { values: null, rejected: false };
  if ([...allowedTaskIds].includes(text)) return { values: [...chips, text], rejected: false };
  const percent = parseBatteryInput(text);
  if (percent == null) return { values: null, rejected: true };
  return { values: [...chips, batteryChipOf(percent)], rejected: false };
};

/** Builds the Autocomplete value list (task ids + at most one battery chip) from a route. */
export const chipsFromRoute = (route) => {
  const deps = Array.isArray(route?.depends_on) ? route.depends_on : [];
  const battery = waitForBatteryOfRoute(route);
  return battery != null ? [...deps, batteryChipOf(battery)] : [...deps];
};

/**
 * Splits the Autocomplete value list back into `{ depends_on, wait_for }`.
 * - At most one battery chip is kept (when the operator picks a new one, the latest wins).
 * - Free-text strings that parse as a battery % become `wait_for: { battery }`; unknown strings are ignored.
 * @param {string[]} values
 * @param {Set<string>|string[]} allowedTaskIds
 * @returns {{ depends_on: string[], wait_for: { battery: number } | undefined }}
 */
export const splitWaitChips = (values, allowedTaskIds) => {
  const allowed = allowedTaskIds instanceof Set ? allowedTaskIds : new Set(allowedTaskIds ?? []);
  const deps = [];
  const seen = new Set();
  let battery = null;

  for (const raw of values ?? []) {
    if (typeof raw !== 'string') continue;
    const fromChip = batteryPercentOfChip(raw);
    if (fromChip != null) {
      battery = fromChip;
      continue;
    }
    if (allowed.has(raw)) {
      if (!seen.has(raw)) {
        seen.add(raw);
        deps.push(raw);
      }
      continue;
    }
    const parsed = parseBatteryInput(raw);
    if (parsed != null) battery = parsed;
  }

  return {
    depends_on: deps,
    wait_for: battery != null ? { battery } : undefined,
  };
};

/** Compact summary shown in the collapsed task header, e.g. "T1, Battery ≥ 80%" or "". */
export const routeWaitSummary = (route) => {
  const parts = Array.isArray(route?.depends_on) ? [...route.depends_on] : [];
  const battery = waitForBatteryOfRoute(route);
  if (battery != null) parts.push(formatBatteryChip(battery));
  return parts.join(', ');
};
