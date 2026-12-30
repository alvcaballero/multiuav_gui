// Single source of truth for event severity colors (server `Event.type`: error,
// warning, info, success, or any other custom value). Colors from the theme's STATUS
// (common/theme/palette.js), so a red event and a red task mean the same thing.
import { STATUS, contrastText } from '../../theme/palette';

const EVENT_COLORS = {
  error: STATUS.failed,
  warning: STATUS.attention,
  info: STATUS.info,
  success: STATUS.done,
};

// Event types that name WHAT happened, not how bad it is (server `EVENT_TYPE`): their severity.
const TYPE_SEVERITY = {
  battery_low: 'warning',
  connection_lost: 'error',
  connection_restored: 'success',
};

/** The severity (error | warning | info | success) of an event type. */
export const eventSeverity = (type) => TYPE_SEVERITY[type] ?? type;

const FALLBACK = STATUS.waiting;

export const eventColor = (type) => EVENT_COLORS[eventSeverity(type)] ?? FALLBACK;
/** The text that reads on `eventColor(type)`. */
export const eventTextColor = (type) => contrastText(eventColor(type));
