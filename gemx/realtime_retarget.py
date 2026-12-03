"""SOMA adapter for the existing HoloRetarget Newton/Warp GPU solver, using G1 23DoF."""
from pathlib import Path
import sys
import yaml
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
CAMERA_TO_ROBOT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


class G1Retargeter:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT.parent / 'class_presentation/assets/g1_23_rev_retarget.xml'))
        if self.model.nq != 30:
            raise ValueError('Expected a free root and 23 actuated joints')
        self.data = mujoco.MjData(self.model)
        with np.load(ROOT / 'assets/soma/SOMA_neutral.npz') as asset:
            self.names = list(asset['t_pose_world__v0.2.0__joint_names'][1:])
        sys.path.insert(0, str(ROOT.parent / 'dependencies/HoloMotion'))
        from holoretarget._engine_impl import HoloNewtonG1Retargeter, SMPLX_BODY_NAMES
        self.input_names = SMPLX_BODY_NAMES
        self.calibration_id = None
        self.freeze_lower = False
        self.fixed_z = True
        self.origin_height = None
        config=yaml.safe_load((ROOT.parent/'hri/supermimic_mj/deploy_robot/policy/deploy.yaml').read_text())
        self.stance=np.asarray(config['default_q'])
        self.new_subject = True
        self.fixed_root = self.model.qpos0[:3].copy()
        self.runner = HoloNewtonG1Retargeter(
            src_human='smplx', robot_asset='holoretarget_mjcf',
            robot_xml=ROOT.parent / 'class_presentation/assets/g1_23_rev_retarget.xml',
            target_config=ROOT.parent / 'class_presentation/assets/smplx_to_g1_23_rev.json',
            expected_dof=23, ik_iterations=1, step_size=.75, use_cuda_graph=True,
            joint_limit_weight=8., max_joint_step=.5, target_table='ik_match_table2',
            root_seed_mode='pelvis', ground_calibration_frames=0,
            ground_calibration_mode='sliding_min', ground_target_scope='all', ground_lift_only=False)
        self.mapping = dict(zip(self.input_names, (
            'Hips','LeftLeg','RightLeg','Spine1','LeftShin','RightShin','Spine2',
            'LeftFoot','RightFoot','Chest','LeftToeBase','RightToeBase','Neck1',
            'LeftShoulder','RightShoulder','Head','LeftArm','RightArm','LeftForeArm',
            'RightForeArm','LeftHand','RightHand','LeftHandMiddle1','RightHandMiddle1')))
        with np.load(ROOT / 'assets/soma/SOMA_neutral.npz') as asset:
            self.bind_rotations = asset['t_pose_world__v0.2.0'][1:, :3, :3]
        self.joint_names = [mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
                            for i in range(1, self.model.njnt)]
        labels = [str(label).split('/')[-1] for label in self.runner._robot_builder.joint_label]
        self.joint_order = [int(self.runner._robot_builder.joint_q_start[labels.index(name)])-7
                            for name in self.joint_names]
        if sorted(self.joint_order) != list(range(23)):
            raise ValueError('Newton and MuJoCo 23DoF joint coordinates do not match')
        self.geoms = [i for i in range(self.model.ngeom) if self.model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH]
        self.asset = []
        for geom in self.geoms:
            mesh = self.model.geom_dataid[geom]
            va, vn = self.model.mesh_vertadr[mesh], self.model.mesh_vertnum[mesh]
            fa, fn = self.model.mesh_faceadr[mesh], self.model.mesh_facenum[mesh]
            self.asset.append({'vertices': self.model.mesh_vert[va:va+vn].tolist(),
                               'faces': self.model.mesh_face[fa:fa+fn].tolist()})

    def update(self, camera_joints, camera_transforms, camera_rotation=None, calibration_id=None, freeze_lower=False, fixed_z=True):
        if calibration_id != self.calibration_id or self.new_subject or freeze_lower != self.freeze_lower or fixed_z != self.fixed_z:
            self.runner.reset_sequence()
            self.calibration_id = calibration_id
            self.new_subject = False
            self.freeze_lower = freeze_lower
            self.fixed_z = fixed_z
            self.origin_height = None
        correction = np.eye(3) if camera_rotation is None else camera_rotation
        camera_to_robot = CAMERA_TO_ROBOT @ correction
        positions = camera_joints @ camera_to_robot.T
        human_root=positions[self.names.index('Hips')].copy()
        if self.origin_height is None:self.origin_height=float(human_root[2])
        target_root=self.fixed_root.copy()
        if not fixed_z:target_root[2]+=(human_root[2]-self.origin_height)*self.runner._root_scale
        positions -= human_root
        positions += target_root / self.runner._root_scale
        # Remove native SOMA bind axes before applying the existing SMPL-X target offsets.
        rotations = camera_to_robot @ camera_transforms[1:, :3, :3] @ np.swapaxes(self.bind_rotations, -1, -2)
        indices = [self.names.index(self.mapping[name]) for name in self.input_names]
        quaternions = Rotation.from_matrix(rotations[indices]).as_quat(scalar_first=True)
        q = self.runner.retarget_from_pico_arrays(positions[indices], quaternions).copy()
        q[:3] = target_root
        if freeze_lower:
            q[3:7]=self.model.qpos0[[4,5,6,3]]
            for index in range(12):q[7+self.joint_order[index]]=self.stance[index]
        self.runner.set_qpos_state(q, update_projection_reference=False)
        self.data.qpos[:3] = q[:3]
        self.data.qpos[3:7] = q[[6,3,4,5]]
        self.data.qpos[7:] = q[7:][self.joint_order]
        mujoco.mj_forward(self.model, self.data)
        return {'qpos': self.data.qpos.tolist(), 'positions': self.data.geom_xpos[self.geoms].tolist(),
                'rotations': self.data.geom_xmat[self.geoms].reshape(-1, 3, 3).tolist(),
                'human_root': camera_joints[self.names.index('Hips')].tolist(),
                'camera_rotation': correction.tolist(), 'imu_compensated': camera_rotation is not None,
                'fixed_z':bool(fixed_z), 'freeze_lower': bool(freeze_lower), 'backend': 'HoloRetarget Newton/Warp CUDA Graph 23DoF'}
