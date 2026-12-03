"""Warm-started position IK from native SOMA joints to the local G1 23DoF REV."""
from pathlib import Path
import yaml
import mink
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
CAMERA_TO_ROBOT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


class PositionIKRetargeter:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT.parent / 'class_presentation/assets/g1_23_rev_retarget.xml'))
        if self.model.nq != 30:
            raise ValueError('Expected a free root and 23 actuated joints')
        self.configuration = mink.Configuration(self.model)
        self.limits = [mink.ConfigurationLimit(self.model)]
        with np.load(ROOT / 'assets/soma/SOMA_neutral.npz') as asset:
            self.names = list(asset['t_pose_world__v0.2.0__joint_names'][1:])
        self.mapping = {
            'pelvis': ('Hips', 100, 20),
            'torso_link': ('Spine1', 10, 0),
            'left_knee_link': ('LeftShin', 30, 0),
            'right_knee_link': ('RightShin', 30, 0),
            'left_ankle_roll_link': ('LeftFoot', 60, 0),
            'right_ankle_roll_link': ('RightFoot', 60, 0),
            'left_shoulder_pitch_link': ('LeftArm', 10, 0),
            'right_shoulder_pitch_link': ('RightArm', 10, 0),
            'left_elbow_link': ('LeftForeArm', 30, 0),
            'right_elbow_link': ('RightForeArm', 30, 0),
            'left_wrist_yaw_reference': ('LeftHand', 50, 0),
            'right_wrist_yaw_reference': ('RightHand', 50, 0),
        }
        self.tasks = {body: mink.FrameTask(frame_name=body, frame_type='body', position_cost=position,
                                           orientation_cost=orientation, lm_damping=1)
                      for body, (_, position, orientation) in self.mapping.items()}
        self.scale = None
        self.root_height = float(self.configuration.q[2])
        self.geoms = [i for i in range(self.model.ngeom) if self.model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH]
        self.new_subject = True
        self.calibration_id = None
        self.freeze_lower=False
        self.fixed_z=True
        self.origin_height=None
        self.stance=np.asarray(yaml.safe_load((ROOT.parent/'hri/supermimic_mj/deploy_robot/policy/deploy.yaml').read_text())['default_q'])

    def update(self, camera_joints, camera_rotation=None, calibration_id=None, freeze_lower=False, fixed_z=True):
        if self.new_subject or calibration_id != self.calibration_id or freeze_lower != self.freeze_lower or fixed_z != self.fixed_z:
            self.configuration.update(self.model.qpos0.copy())
            self.scale = None
            self.new_subject = False
            self.calibration_id = calibration_id
            self.freeze_lower=freeze_lower
            self.fixed_z=fixed_z
            self.origin_height=None
        correction = np.eye(3) if camera_rotation is None else camera_rotation
        joints = camera_joints @ (CAMERA_TO_ROBOT @ correction).T
        index = {name: i for i, name in enumerate(self.names)}
        root = joints[index['Hips']]
        if self.scale is None:
            legs = []
            for side in ('Left', 'Right'):
                hip, knee, foot = [joints[index[side+part]] for part in ('Leg', 'Shin', 'Foot')]
                legs.append(np.linalg.norm(hip-knee)+np.linalg.norm(knee-foot))
            self.scale = 0.65 / max(float(np.mean(legs)), 0.3)
        if self.origin_height is None:self.origin_height=float(root[2])
        base = np.array([0., 0., self.root_height])
        if not fixed_z:base[2]+=(root[2]-self.origin_height)*self.scale
        targets = (joints-root)*self.scale + base
        lateral = joints[index['LeftLeg']]-joints[index['RightLeg']]
        up = joints[index['Chest']]-root
        up /= max(np.linalg.norm(up), 1e-6)
        forward = np.cross(lateral, up)
        forward /= max(np.linalg.norm(forward), 1e-6)
        lateral = np.cross(up, forward)
        rotation = Rotation.from_matrix(np.stack([forward, lateral, up], axis=1)).as_quat(scalar_first=True)
        for body, (name, _, _) in self.mapping.items():
            self.tasks[body].set_target(mink.SE3.from_rotation_and_translation(mink.SO3(rotation), targets[index[name]]))
        for _ in range(3):
            velocity = mink.solve_ik(self.configuration, list(self.tasks.values()), .033, solver='daqp', damping=.1, limits=self.limits)
            self.configuration.integrate_inplace(velocity, .033)
        qpos = self.configuration.q.copy()
        qpos[:3] = base
        if freeze_lower:
            qpos[3:7]=self.model.qpos0[3:7]
            qpos[7:19]=self.stance[:12]
        self.configuration.update(qpos)
        data = self.configuration.data
        return {'qpos': self.configuration.q.tolist(), 'positions': data.geom_xpos[self.geoms].tolist(),
                'rotations': data.geom_xmat[self.geoms].reshape(-1, 3, 3).tolist(),
                'human_root': camera_joints[index['Hips']].tolist()}
