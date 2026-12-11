"""Character rotations for the USD/PhysX articulation and mesh overlay."""

import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "examples"), str(ROOT / "movin_sdk_python")]

from bvh_utils import extract_bvh_local_quats_yup
from character_pose import actor_rest_quats, physx_pose_from_yup
from movin_sdk_python.utils.isaac_lab_utils import process_movin_bones_for_isaaclab
from movin_sdk_python.utils.movinman_mesh_utils import extract_movin_local_quats_yup
from movin_sdk_python.utils.skeleton_presets import detect_preset_from_bone_names, get_preset


class CharacterPoseTests(unittest.TestCase):
    def test_partial_v4_frame_matches_across_bvh_and_osc(self):
        v4 = get_preset("movinman_v4")
        rest = actor_rest_quats(v4)
        names = ["Hips", "RightArm", "LeftHandThumb1"]
        angles = [[5, 40, 0], [35, 20, 75], [0, 0, 0]]
        quats = Rotation.from_euler("XYZ", angles, degrees=True).as_quat(scalar_first=True)
        positions = np.array([[1., 2., 3.], [0., 0., 0.], [0., 0., 0.]])
        bones = [
            dict(bone_name=n, bone_index=i, parent_index=-1 if i == 0 else 0,
                 p=p * [-1, 1, 1], q=q * [1, 1, -1, -1], rq=[1, 0, 0, 0])
            for i, (n, p, q) in enumerate(zip(names, positions, quats))
        ]
        live, pos = extract_movin_local_quats_yup(bones, v4.body_names, rest_quats=rest)
        bvh, bvh_pos = extract_bvh_local_quats_yup(
            quats, positions, names, v4.body_names, rest_quats=rest
        )
        np.testing.assert_allclose(live, bvh)
        np.testing.assert_allclose(pos, bvh_pos)
        right_thumb = v4.body_names.index("RightHandThumb1")
        thumb_rotation = Rotation.from_quat(live[right_thumb], scalar_first=True)
        self.assertAlmostEqual(np.degrees(thumb_rotation.magnitude()), 60.4, delta=0.1)
        np.testing.assert_allclose(live[v4.body_names.index("LeftHandThumb1")], [1, 0, 0, 0])

        # Three PhysX DOFs are an axis-angle vector in Z-up, even for mixed rotations.
        root, _, dofs = physx_pose_from_yup(live, pos, "coord_equivalent")
        np.testing.assert_allclose(root, [1, -3, 2])
        axis_change = Rotation.from_euler("x", 90, degrees=True)
        for name in ("RightArm", "RightHandThumb1", "LeftHandThumb1"):
            i = v4.body_names.index(name)
            expected = axis_change * Rotation.from_quat(live[i], scalar_first=True) * axis_change.inv()
            simulated = Rotation.from_rotvec(dofs.reshape(-1, 3)[i - 1])
            self.assertLess((simulated.inv() * expected).magnitude(), 1e-6, name)

    def test_v3_studio_fingers_only_fills_missing_joints(self):
        preset = get_preset("movinman_v3")
        rest = actor_rest_quats(preset, v3_studio_fingers=True)
        names = ["Hips", "RightHandThumb1", "LeftHandIndex1"]
        quats = np.array([[1., 0., 0., 0.], [1., 0., 0., 0.], [0.5, 0.5, 0.5, 0.5]])
        positions = np.zeros((len(names), 3))
        bones = [
            dict(bone_name=name, bone_index=i, parent_index=-1 if i == 0 else 0,
                 p=pos, q=q * [1, 1, -1, -1])
            for i, (name, pos, q) in enumerate(zip(names, positions, quats))
        ]
        live, _ = extract_movin_local_quats_yup(bones, preset.body_names, rest_quats=rest)
        bvh, _ = extract_bvh_local_quats_yup(
            quats, positions, names, preset.body_names, rest_quats=rest
        )
        np.testing.assert_allclose(live, bvh)
        for name, received in zip(names, quats):
            np.testing.assert_allclose(live[preset.body_names.index(name)], received)
        for name, angle in [("LeftHandThumb1", -60.4), ("LeftHandThumb2", 20.5),
                            ("RightHandThumb2", -20.4), ("RightHandPinky1", -35.0),
                            ("RightHandThumb3", 0.0), ("RightArm", 0.0)]:
            expected = Rotation.from_euler("y", angle, degrees=True).as_quat(scalar_first=True)
            np.testing.assert_allclose(live[preset.body_names.index(name)], expected, atol=1e-12)

    def test_v3_finger_option_leaves_other_presets_unchanged(self):
        self.assertIsNone(actor_rest_quats(get_preset("movinman"), v3_studio_fingers=True))
        v4 = get_preset("movinman_v4")
        np.testing.assert_array_equal(actor_rest_quats(v4, v3_studio_fingers=True), actor_rest_quats(v4))

    def test_older_presets_keep_stream_pose_and_identity_fallback(self):
        bones = [dict(bone_index=0, parent_index=-1, bone_name="Hips",
                      p=[1, 2, 3], q=[0.5, 0.5, -0.5, 0.5])]
        shared_names = get_preset("movinman_v4").body_names
        self.assertEqual(detect_preset_from_bone_names(shared_names).name, "movinman_v3")
        for name in ("movinman", "movinman_v3"):
            preset = get_preset(name)
            self.assertIsNone(actor_rest_quats(preset))
            local, pos = extract_movin_local_quats_yup(bones, preset.body_names)
            for mode in ("coord_equivalent", "isaac_world"):
                expected = process_movin_bones_for_isaaclab(bones, preset.joint_bones, mode)
                got = physx_pose_from_yup(local, pos, mode)
                for a, b in zip(got, expected):
                    np.testing.assert_allclose(a, b)
