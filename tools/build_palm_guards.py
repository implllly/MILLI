"""Build Everyday convex palm sections from the registered HDF5 geometry."""

from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from engine.milli_robots.rig import compile_model
from tools.build_finger_guards import slices

OUTPUT = Path(__file__).resolve().parents[1] / "engine/milli_living/palm_sections.npz"


def palm_sections(platform):
    """Slice across the slide direction, in the wrist frame (mm)."""
    model, _, _ = compile_model(platform)
    body = model.body("L/link6" if platform == "dual_piper" else "link6").id
    index = next(
        i
        for i in np.flatnonzero(model.geom_bodyid == body)
        if model.geom_group[i] == 2 and model.mesh(model.geom_dataid[i]).name == "link6"
    )
    mesh = model.geom_dataid[index]
    v, f = model.mesh_vertadr[mesh], model.mesh_faceadr[mesh]
    vertices = model.mesh_vert[v : v + model.mesh_vertnum[mesh]].astype(float)
    faces = model.mesh_face[f : f + model.mesh_facenum[mesh]]
    matrix = Rotation.from_quat(np.roll(model.geom_quat[index], -1)).as_matrix()
    wrist = (vertices @ matrix.T + model.geom_pos[index]) * 1000
    # Separate the rail overhangs from the thick drive. Include all triangles
    # crossing a cut on both sides, even where no original vertex lies on it.
    cuts = (28.7, 30.5, 81.0) if platform == "l5" else (12.0, 28.6, 31.0)
    split = (*(-x for x in reversed(cuts)), *cuts)
    for part in slices(wrist[:, [0, 2, 1]], faces, split):
        xyz = np.unique(part[:, [0, 2, 1]].round(5), axis=0)
        yield xyz[ConvexHull(xyz).vertices] * 0.001


def build(path=OUTPUT):
    sections = {
        f"{robot}_{i}": cloud
        for robot in ("piper", "l5")
        for i, cloud in enumerate(palm_sections(robot))
    }
    np.savez_compressed(path, **sections)


if __name__ == "__main__":
    build()
