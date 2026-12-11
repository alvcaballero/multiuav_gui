import { PropertyBinding, Quaternion, Vector3 } from 'three';

// Poses a GLB with resolved joints (server/models/markers/definitionResolver.js),
// so the GLB moves with the same state the planner uses instead of staying
// frozen in the pose it was modeled in. Two sources, same `{name, joint}` shape:
// the links of POST /api/markers/types/:id/definition/model (the type editor's
// compare viewer) and each element item's `joints` (planning getDefault, the
// 3D scene).
//
// Convention the GLB must follow (server/data/element-types/12-wind-turbine/
// model.glb does): each moving node is named like its YAML link and is
// modeled with that joint at 0. Its rest transform is then the link's
// `origin`, and the joint is applied on top of it, the same order as
// T = origin @ joint in the resolver and in DefinitionModelTree.jsx.
// Nothing here is specific to a type: the YAML says what moves and by how much.

// INSEM is Z-up; glTF is Y-up (Blender's "+Y Up" export maps (x, y, z) to
// (x, z, -y)). A joint axis is local to its link, and the export applies the
// same change of basis to every node, so the mapping holds at any depth.
const zUpToYUp = ([x, y, z]) => new Vector3(x, z, -y).normalize();

const isMoving = (link) => link.joint?.type === 'revolute' || link.joint?.type === 'prismatic';

// GLTFLoader sanitizes node names (spaces, dots…), so look links up the same way.
const findNode = (scene, linkName) =>
  scene.getObjectByName(PropertyBinding.sanitizeNodeName(linkName));

/**
 * Sets every articulated link's node from its rest pose plus its resolved joint.
 * Idempotent: the rest pose is saved on first use (as arrays, so it survives
 * Object3D.clone's JSON copy of userData) and every call starts from it.
 * Mutates `scene`: pass a clone, never the cached gltf.scene.
 * @param {THREE.Object3D} scene - GLB scene clone
 * @param {Array<{name: string, joint: {type: string, axis?: number[], angleRad?: number, distance?: number}}>} links
 */
export function applyJoints(scene, links) {
  const turn = new Quaternion();
  for (const link of links ?? []) {
    if (!isMoving(link)) continue;
    const node = findNode(scene, link.name);
    if (!node) continue;

    node.userData.jointRest ??= {
      quaternion: node.quaternion.toArray(),
      position: node.position.toArray(),
    };
    const rest = node.userData.jointRest;
    node.quaternion.fromArray(rest.quaternion);
    node.position.fromArray(rest.position);

    const axis = zUpToYUp(link.joint.axis);
    if (link.joint.type === 'revolute') {
      node.quaternion.multiply(turn.setFromAxisAngle(axis, link.joint.angleRad));
    } else {
      // The axis is in the link frame (after its origin rotation), so rotate it into the parent's frame.
      node.position.addScaledVector(axis.applyQuaternion(node.quaternion), link.joint.distance);
    }
  }
}

/**
 * Articulated links the GLB has no node for: those stay frozen whatever the
 * state says, which is what a GLB modeled before this convention looks like.
 * @returns {string[]} link names
 */
export function missingJointNodes(scene, links) {
  return (links ?? [])
    .filter((link) => isMoving(link) && !findNode(scene, link.name))
    .map((link) => link.name);
}
