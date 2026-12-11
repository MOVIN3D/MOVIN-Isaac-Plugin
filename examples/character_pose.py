"""Local character rotations shared by the Isaac articulation and mesh overlay."""

import numpy as np

from movin_sdk_python.utils.isaac_lab_utils import (
    _apply_forward_mode_to_root,
    quat_to_exp_map,
    yup_to_zup_quat,
    yup_to_zup_vec,
)
from movin_sdk_python.utils.skeleton_presets import MOVINMAN_V3_PRESET, MOVINMAN_V4_PRESET


# MOVIN Studio 2eb2e726e, MOVINman_V3_Puppet.prefab, source Actor.Bones.
# These joints rotate about local Y in the SDK's right-handed Y-up frame.
# The two second thumb joints have slightly different rest angles.
_V3_FINGER_REST_Y_DEGREES = {
    "RightHandThumb1": 60.4, "RightHandThumb2": -20.4,
    "RightHandIndex1": 5.0, "RightHandMiddle1": -10.0,
    "RightHandRing1": -15.0, "RightHandPinky1": -35.0,
    "LeftHandThumb1": -60.4, "LeftHandThumb2": 20.5,
    "LeftHandIndex1": -5.0, "LeftHandMiddle1": 10.0,
    "LeftHandRing1": 15.0, "LeftHandPinky1": 35.0,
}


def actor_rest_quats(preset, *, v3_studio_fingers=False):
    """RH Y-up local wxyz rotations for missing joints, or None for identity."""
    if preset == MOVINMAN_V3_PRESET and v3_studio_fingers:
        rest = np.tile([1.0, 0.0, 0.0, 0.0], (len(preset.body_names), 1))
        for name, degrees in _V3_FINGER_REST_Y_DEGREES.items():
            half_angle = np.deg2rad(degrees) / 2
            rest[preset.body_names.index(name)] = [np.cos(half_angle), 0, np.sin(half_angle), 0]
        return rest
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
