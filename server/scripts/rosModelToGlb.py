# /// script
# dependencies = ["trimesh", "pycollada", "numpy", "networkx", "lxml"]
# ///
"""Converts a ROS/Gazebo mesh (Z up, X forward, Y left; .glb/.dae/.stl) into a GLB for the 3D view
(Y up, the vehicle's front toward -Z, which is how R3FDevices turns a device with its course).

    uv run server/scripts/rosModelToGlb.py <mesh> <out.glb>

The meshes of a simulator model are already in its base_link frame, in metres, so only the axes change.
"""
import sys

import numpy as np
import trimesh

# three (x, y, z) = (-ros_y, ros_z, -ros_x): ros +X (front) -> -Z, ros +Y (port) -> -X, ros +Z (up) -> +Y.
ROS_TO_THREE = np.array(
    [
        [0, -1, 0, 0],
        [0, 0, 1, 0],
        [-1, 0, 0, 0],
        [0, 0, 0, 1],
    ],
    dtype=float,
)


def main(src: str, dst: str) -> None:
    scene = trimesh.load(src, force="scene")
    scene.apply_transform(ROS_TO_THREE)
    scene.export(dst)
    print(f"{dst}: bounds {scene.bounds.round(3).tolist()}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
