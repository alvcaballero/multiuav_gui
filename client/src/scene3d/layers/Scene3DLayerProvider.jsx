import { createContext, use, useMemo, useCallback, useState } from 'react';
import usePersistedState from '../../common/util/usePersistedState';
import useGroundStyles from '../core/useGroundStyles';

const Scene3DLayerContext = createContext(null);

// Registry of togglable "layers" and base ground style of the 3D scene —
// the 3D-view equivalent of MapView + MapSwitcher in the 2D map.
export function Scene3DLayerProvider({ children }) {
  const [layers, setLayers] = useState({}); // id -> title, for currently mounted layers
  const [hidden, setHidden] = usePersistedState('hiddenScene3DLayers', ['Underwater view']);
  const [selectedGroundId, setSelectedGroundId] = usePersistedState('selectedScene3DGround', null);
  const groundStyles = useGroundStyles();

  const activeGroundStyle = useMemo(() => {
    const chosen = selectedGroundId && groundStyles.find((s) => s.id === selectedGroundId);
    if (chosen) return chosen;
    return (
      groundStyles.find((s) => s.id === 'martin' && s.available) ||
      groundStyles.find((s) => s.id === 'openFreeMap' && s.available) ||
      groundStyles.find((s) => s.id === 'osm' && s.available) ||
      groundStyles.find((s) => s.id === 'offline')
    );
  }, [groundStyles, selectedGroundId]);

  const registerLayer = useCallback((id, title) => {
    setLayers((prev) => (prev[id] === title ? prev : { ...prev, [id]: title }));
  }, []);

  const unregisterLayer = useCallback((id) => {
    setLayers((prev) => {
      if (!(id in prev)) return prev;
      const next = { ...prev };
      delete next[id];
      return next;
    });
  }, []);

  const value = useMemo(
    () => ({
      layers,
      registerLayer,
      unregisterLayer,
      hidden,
      setHidden,
      groundStyles,
      activeGroundStyle,
      selectedGroundId: activeGroundStyle?.id ?? 'offline',
      setSelectedGroundId,
    }),
    [
      layers,
      hidden,
      registerLayer,
      unregisterLayer,
      setHidden,
      groundStyles,
      activeGroundStyle,
      setSelectedGroundId,
    ],
  );

  return <Scene3DLayerContext value={value}>{children}</Scene3DLayerContext>;
}

export function useScene3DLayerContext() {
  const ctx = use(Scene3DLayerContext);
  if (!ctx) {
    throw new Error('useSceneLayer debe usarse dentro de <Scene3DLayerProvider>');
  }
  return ctx;
}
