// The name a base goes by in the planning page: the one it has, else its place in the list. The Elements and
// Assignments tabs both use it, so the same base reads the same in both.
export const baseLabel = (base, index, type = 'Base') => base.name || `${type} ${index + 1}`;
