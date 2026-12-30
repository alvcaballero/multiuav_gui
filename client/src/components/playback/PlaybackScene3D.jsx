import { useMemo } from 'react';
import Scene3DCanvas from '../../scene3d/Scene3DCanvas';
import R3FReplay, { replayObjectName } from '../../scene3d/scene/R3FReplay';

const NO_POSITIONS = {};

/** The 3D side of PlaybackView. Its own module so three.js only loads when somebody opens it. */
const PlaybackScene3D = ({ tracks, paths, clock, followId, routes, markers, positions }) => {
  const recorded = useMemo(
    () => ({
      routes,
      markers,
      positions: positions ?? NO_POSITIONS,
      followName: followId == null ? null : replayObjectName(followId),
    }),
    [routes, markers, positions, followId],
  );
  return (
    <Scene3DCanvas style={{ height: '100%' }} recorded={recorded}>
      <R3FReplay tracks={tracks} paths={paths} clock={clock} followId={followId} />
    </Scene3DCanvas>
  );
};

export default PlaybackScene3D;
