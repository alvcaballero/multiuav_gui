// What a GCS → drone MQTT envelope carries besides the message itself (see docs/decisions/mqtt.md).
//
// JSON has no NaN: `JSON.stringify` writes null for it, and PX4 reads NaN as "unset" (the gimbal rates of
// DO_GIMBAL_MANAGER_PITCHYAW, where a finite 0 does not move it). The bare `NaN` token would break any strict parser
// on the drone (nlohmann rejects it, Python accepts it), so the envelope stays standard JSON and names the fields that
// were NaN instead: the value goes as null and `nan` lists its path as a JSON Pointer (RFC 6901) into the message.
// The drone's bridge sets those fields to NaN after parsing and before building the ROS message.

const escapePointer = (key) => String(key).replaceAll('~', '~0').replaceAll('/', '~1');

/**
 * A copy of `value` with every NaN replaced by null, and where they were.
 * @param {*} value what the command encoder built (JSON-shaped: objects, arrays, numbers, strings, booleans, null)
 * @returns {{ value: *, nan: string[] }} `nan` is empty when nothing was NaN
 */
export function splitNaN(value) {
  const nan = [];
  const walk = (node, pointer) => {
    if (typeof node === 'number') {
      if (Number.isNaN(node)) {
        nan.push(pointer);
        return null;
      }
      return node;
    }
    if (Array.isArray(node)) return node.map((item, i) => walk(item, `${pointer}/${i}`));
    if (node && typeof node === 'object') {
      return Object.fromEntries(Object.entries(node).map(([key, item]) => [key, walk(item, `${pointer}/${escapePointer(key)}`)]));
    }
    return node;
  };
  return { value: walk(value, ''), nan };
}
