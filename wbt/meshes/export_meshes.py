"""Export the Webots per-part OBJ meshes from the assembled snap.py GLB."""

import argparse
from pathlib import Path

import trimesh


HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
DEFAULT_SOURCE = REPO_ROOT / "out" / "snap" / "teeter.glb"


def export_meshes(source: Path, output_dir: Path) -> None:
    scene = trimesh.load(source, force="scene")

    for node_name in scene.graph.nodes_geometry:
        transform, geometry_name = scene.graph[node_name]
        mesh = scene.geometry[geometry_name]
        vertices = trimesh.transform_points(mesh.vertices, transform)

        # snap.py writes glTF in millimetres and Y-up. Webots uses metres,
        # Z-up, with the assembly origin at the wheel axle.
        vertices = vertices[:, [0, 2, 1]] * [0.001, -0.001, 0.001]
        vertices[:, 2] -= 0.0325
        converted = trimesh.Trimesh(vertices=vertices, faces=mesh.faces, process=False)

        path = output_dir / f"{node_name}.obj"
        with path.open("w", encoding="ascii", newline="\n") as obj:
            obj.write("# Teeter assembly mesh, converted from out/snap/teeter.glb to metres and Z-up.\n")
            for vertex in converted.vertices:
                obj.write("v " + " ".join(f"{value:.9g}" for value in vertex) + "\n")
            for normal in converted.face_normals:
                obj.write("vn " + " ".join(f"{value:.9g}" for value in normal) + "\n")
            for index, face in enumerate(converted.faces, start=1):
                obj.write("f " + " ".join(f"{vertex + 1}//{index}" for vertex in face) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output-dir", type=Path, default=HERE)
    args = parser.parse_args()
    export_meshes(args.source, args.output_dir)


if __name__ == "__main__":
    main()
