// Shared reference to the active ThreeGeoPlay instance (set by MapVectorGround)
// so scene utilities such as the 3D inspector can call pickFeature / getHeightAt.
export const activeGeoPlayRef = { current: null };
