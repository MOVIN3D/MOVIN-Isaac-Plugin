"""Local character rotations shared by the Isaac articulation and mesh overlay."""

import numpy as np

from movin_sdk_python.utils.isaac_lab_utils import (
    _apply_forward_mode_to_root,
    quat_to_exp_map,
    yup_to_zup_quat,
    yup_to_zup_vec,
)
from movin_sdk_python.utils.skeleton_presets import MOVINMAN_V4_PRESET


def actor_rest_quats(preset):
    """RH Y-up rotations for omitted bones. Legacy and V3 default to identity."""
    if preset != MOVINMAN_V4_PRESET:
        return None
    with np.load(preset.mesh_npz_path, allow_pickle=False) as asset:
        return asset["actor_rest_quats"]


def physx_pose_from_yup(local_quats, root_pos, forward_mode):
    """Convert a root and local wxyz rotations to the imported PhysX articulation.

    Isaac Sim imports each body's three MJCF hinges as a spherical joint.
    Its three DOFs consume a rotation vector, including for the V4 MJCF.
    """
    pos, quat = _apply_forward_mode_to_root(
        yup_to_zup_vec(root_pos), yup_to_zup_quat(local_quats[0]), forward_mode
    )
    dofs = np.empty((len(local_quats) - 1, 3))
    for i, q in enumerate(local_quats[1:]):
        dofs[i] = quat_to_exp_map(yup_to_zup_quat(q))
    return pos, quat, dofs.ravel()
