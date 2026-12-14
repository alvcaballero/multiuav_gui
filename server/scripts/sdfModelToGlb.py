# /// script
# dependencies = ["trimesh", "pycollada", "numpy", "networkx", "lxml", "fast-simplification", "Pillow"]
# ///
"""Assembles the visual meshes of a Gazebo SDF model into ONE GLB for the 3D view (Y up, front toward -Z).

    uv run server/scripts/sdfModelToGlb.py <model.sdf> <out.glb> [keep]

Every <visual> with a <mesh>, <box>, <cylinder> or <sphere> is placed with its link and visual poses and its scale
(the model's own pose is ignored: the origin is the body). A mesh file's own unit is applied (inches in the rc_cessna). `model://<name>/...` is looked up next to the model's folder. Meshes above a
few thousand faces are decimated to `keep` of their faces ONLY if it is given and below 1 (default 1.0: no
decimation), and each keeps its material's main colour as vertex colour (textures are dropped). Decimating is not
free: quadric decimation eats thin sheets, and at 0.2 the x500's plates, arms and flight controller came out as
holes (0.5 is still fine, 0.35 already thins the flight controller). The result is a single mesh: one draw call per drone.
"""
import json
import struct
import sys
from pathlib import Path

import numpy as np
import trimesh
from lxml import etree
from trimesh import transformations as tf

# three (x, y, z) = (-ros_y, ros_z, -ros_x): front (+X) -> -Z, port (+Y) -> -X, up (+Z) -> +Y.
ROS_TO_THREE = np.array([[0, -1, 0, 0], [0, 0, 1, 0], [-1, 0, 0, 0], [0, 0, 0, 1]], dtype=float)
DECIMATE_ABOVE = 2000
GREY = [64, 64, 64, 255]  # Gazebo/DarkGrey, the props of the x500
JSON_CHUNK = 0x4E4F534A  # 'JSON'


def pose(text):
    x, y, z, roll, pitch, yaw = (float(v) for v in (text or '0 0 0 0 0 0').split())
    m = tf.euler_matrix(roll, pitch, yaw, 'sxyz')  # SDF: R = Rz(yaw) Ry(pitch) Rx(roll)
    m[:3, 3] = [x, y, z]
    return m


def pose_of(node):
    child = node.find('pose')
    return pose(child.text.strip() if child is not None and child.text else None)


def base_color(mesh):
    """The colour of the material the mesh was split by (a COLLADA file gives one geometry per material).
    `visual.main_color` is NOT it: on a textured material it answers trimesh's default grey, and the model lost its colours."""
    material = getattr(mesh.visual, 'material', None)
    color = getattr(material, 'baseColorFactor', None)
    if color is None:
        return GREY
    color = [int(c) for c in color]
    texture = getattr(material, 'baseColorTexture', None)
    if texture is not None:  # textures are dropped: a textured material (the x500's carbon fibre, factor white) keeps its average
        mean = np.asarray(texture.convert('RGB'), dtype=float).reshape(-1, 3).mean(axis=0)
        color = [int(c * m / 255) for c, m in zip(color[:3], mean)] + [color[3]]
    return color


def solid_material(glb):
    """Gives the GLB a material: matte, and DOUBLE-sided.

    A vertex-coloured GLB carries none, and three.js then uses the glTF default: metallic 1 (near black under the
    scene's environment) and single-sided. CAD meshes (the x500's frame) do not wind their faces consistently, so
    with one side only about half of them vanish and the drone looks hollow. Gazebo draws both sides."""
    json_len = struct.unpack('<I', glb[12:16])[0]
    doc = json.loads(glb[20:20 + json_len])
    doc['materials'] = [{'pbrMetallicRoughness': {'metallicFactor': 0.1, 'roughnessFactor': 0.7}, 'doubleSided': True}]
    for mesh in doc['meshes']:
        for primitive in mesh['primitives']:
            primitive['material'] = 0
    text = json.dumps(doc, separators=(',', ':')).encode()
    text += b' ' * (-len(text) % 4)  # a chunk is a multiple of 4 bytes; JSON ignores trailing spaces
    rest = glb[20 + json_len:]
    return glb[:8] + struct.pack('<III', 20 + len(text) + len(rest), len(text), JSON_CHUNK) + text + rest


def weld(mesh):
    """Merges the vertices that are the same point AND the same colour. Lossless (same faces, same shape): a mesh that
    is not decimated keeps every vertex once per face corner it came with, and the file is twice the size."""
    colors = mesh.visual.vertex_colors
    key = np.hstack([mesh.vertices.astype(np.float32), colors.astype(np.float32)])
    _, first, inverse = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inverse = inverse.reshape(-1)
    return trimesh.Trimesh(vertices=mesh.vertices[first], faces=inverse[mesh.faces], vertex_colors=colors[first], process=False)


def unit_to_meters(scene):
    """Meters per unit of the file. trimesh reports `meters` or `0.0254 * meters` (a .dae with a custom unit)."""
    units = scene.units
    if not units or units == 'meters':
        return 1.0
    if '*' in units:
        return float(units.split('*')[0])
    return trimesh.units.unit_conversion(units, 'meters')


def primitive(visual):
    """The box, cylinder or sphere of a <visual> (None for anything else, e.g. the `plane` decals of the x500's
    flight controller), coloured by its <material><diffuse> (grey when it has none). A cylinder's axis is Z, as in trimesh."""
    geometry = visual.find('geometry')
    if geometry is None:
        return None
    if geometry.find('box') is not None:
        mesh = trimesh.creation.box(extents=[float(v) for v in geometry.findtext('box/size').split()])
    elif geometry.find('cylinder') is not None:
        mesh = trimesh.creation.cylinder(radius=float(geometry.findtext('cylinder/radius')),
                                         height=float(geometry.findtext('cylinder/length')), sections=24)
    elif geometry.find('sphere') is not None:
        mesh = trimesh.creation.icosphere(subdivisions=2, radius=float(geometry.findtext('sphere/radius')))
    else:
        return None
    diffuse = visual.findtext('material/diffuse')
    color = [int(round(float(v) * 255)) for v in diffuse.split()[:3]] + [255] if diffuse else GREY
    mesh.visual = trimesh.visual.ColorVisuals(mesh, vertex_colors=np.tile(color, (len(mesh.vertices), 1)))
    return mesh


def colored(mesh, keep):
    color = base_color(mesh)
    if keep < 1 and len(mesh.faces) > DECIMATE_ABOVE:
        mesh = mesh.simplify_quadric_decimation(face_count=max(int(len(mesh.faces) * keep), 200))
    mesh.visual = trimesh.visual.ColorVisuals(mesh, vertex_colors=np.tile(color, (len(mesh.vertices), 1)))
    return mesh


def main(sdf_path, out, keep):
    sdf = Path(sdf_path).resolve()
    root = sdf.parent.parent  # model://<name>/... lives next to the model's folder
    parts = []
    for link in etree.parse(str(sdf)).iter('link'):
        link_pose = pose_of(link)
        for visual in link.findall('visual'):
            mesh_node = visual.find('geometry/mesh')
            if mesh_node is None:
                solid = primitive(visual)
                if solid is not None:  # a box, cylinder or sphere of the SDF (a VTOL's booms and motors, a plane's wheels)
                    solid.apply_transform(ROS_TO_THREE @ link_pose @ pose_of(visual))
                    parts.append(solid)
                continue
            uri = mesh_node.findtext('uri').strip().replace('model://', '')
            scale = [float(v) for v in (mesh_node.findtext('scale') or '1 1 1').split()]
            scene = trimesh.load(root / uri, force='scene')
            # The file's own unit (a .dae in inches says `meter="0.0254"`) comes BEFORE the SDF scale, as in Gazebo.
            world = link_pose @ pose_of(visual) @ np.diag([*(s * unit_to_meters(scene) for s in scale), 1.0])
            for geometry in scene.dump():  # dump() applies the node transforms of the file, NOT its unit
                geometry = colored(geometry, keep)
                geometry.apply_transform(ROS_TO_THREE @ world)
                parts.append(geometry)
    merged = weld(trimesh.util.concatenate(parts))
    Path(out).write_bytes(solid_material(merged.export(file_type='glb')))
    print(f'{out}: {len(parts)} parts, {len(merged.faces)} faces, bounds {merged.bounds.round(3).tolist()}')


if __name__ == '__main__':
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) == 4 else 1.0)
