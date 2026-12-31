import path from 'node:path';

/** Absolute path of `relative` under `root`, or null when it would leave that folder. */
export const resolveInside = (root, relative) => {
  const base = path.resolve(root);
  const target = path.resolve(base, `./${relative}`);
  const fromBase = path.relative(base, target);
  const outside = fromBase === '..' || fromBase.startsWith(`..${path.sep}`);
  return outside ? null : target;
};
