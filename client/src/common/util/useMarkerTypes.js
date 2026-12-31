import { useState, useEffect } from 'react';

let cachedTypes = null;

// The ElementType a KML import and a line drawn in planning use. Looked up by name: the PK is an
// opaque autoincrement id. The server stores names with hyphens for inner spaces
// (server/schemas/zod/markers.js › normalizeTypeName), so it is 'Power-Tower', not 'Power Tower'.
export const POWER_TOWER_TYPE_NAME = 'Power-Tower';

export const useMarkerTypes = () => {
  const [types, setTypes] = useState(cachedTypes || []);
  const [loading, setLoading] = useState(!cachedTypes);

  useEffect(() => {
    if (cachedTypes) return;
    const controller = new AbortController();
    fetch('/api/markers/types', { signal: controller.signal })
      .then((res) => {
        // An error body must not be cached as the list of types.
        if (!res.ok) throw new Error(res.statusText);
        return res.json();
      })
      .then((data) => {
        cachedTypes = data;
        setTypes(data);
      })
      .catch(() => {})
      .finally(() => setLoading(false));
    return () => controller.abort();
  }, []);

  return { types, loading };
};

// Call after creating/editing/deleting an ElementType so the next mount of
// useMarkerTypes() (e.g. navigating back to the map/3D view) refetches instead
// of reusing the stale module-level cache.
export function invalidateMarkerTypesCache() {
  cachedTypes = null;
}
