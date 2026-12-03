"""Read recorded action frames and reconstruct the four synchronized scene tracks."""
from functools import lru_cache
import json
from pathlib import Path
import threading
import mujoco
import numpy as np
from motion_recording import ROOT, RECORDINGS, LIBRARY


class MotionPlayback:
    def __init__(self):
        self.lock=threading.Lock();self.models={};self.body=None

    def model(self,physics=False):
        key='physics' if physics else 'reference'
        if key not in self.models:
            name='g1_23_rev_physics.xml' if physics else 'g1_23_rev_retarget.xml'
            model=mujoco.MjModel.from_xml_path(str(ROOT.parent/'class_presentation/assets'/name))
            data=mujoco.MjData(model)
            geoms=[i for i in range(model.ngeom) if model.geom_type[i]==mujoco.mjtGeom.mjGEOM_MESH]
            self.models[key]=(model,data,geoms)
        return self.models[key]

    def robot(self,qpos,physics=False):
        if np.asarray(qpos).shape!=(30,):return None
        model,data,geoms=self.model(physics);data.qpos[:]=qpos;mujoco.mj_forward(model,data)
        return {'qpos':np.asarray(qpos).tolist(),'positions':data.geom_xpos[geoms].tolist(),'rotations':data.geom_xmat[geoms].reshape(-1,3,3).tolist()}

    def assets(self,physics=False):
        with self.lock:
            model,_,geoms=self.model(physics);assets=[]
            for geom in geoms:
                mesh=model.geom_dataid[geom];va=model.mesh_vertadr[mesh];vn=model.mesh_vertnum[mesh];fa=model.mesh_faceadr[mesh];fn=model.mesh_facenum[mesh]
                assets.append({'vertices':model.mesh_vert[va:va+vn].tolist(),'faces':model.mesh_face[fa:fa+fn].tolist()})
            return assets

    @lru_cache(maxsize=24)
    def index(self,folder):
        frames=[]
        for path in sorted((folder/'frames').glob('*.npz')):
            with np.load(path) as frame:frames.append((float(frame['timestamp']),path))
        if not frames and folder.parent == LIBRARY.resolve():
            metadata=json.loads((folder/'metadata.json').read_text())
            source=(RECORDINGS/metadata.get('source_recording','')).resolve()
            if source.parent==RECORDINGS.resolve():
                frames=[row for row in self.index(source) if metadata.get('start',0)-1e-9<=row[0]<metadata.get('end',float('inf'))-1e-9]
        return frames

    def frame(self,identifier,seconds,kind='recordings'):
        root={'recordings':RECORDINGS,'library':LIBRARY}.get(kind)
        if root is None:raise ValueError('未知素材类型')
        folder=(root/identifier).resolve()
        if folder.parent!=root.resolve():raise ValueError('无效素材编号')
        metadata=json.loads((folder/'metadata.json').read_text())
        if metadata['status']!='ready':raise ValueError('素材尚未完成')
        offset=metadata.get('start',0) if kind=='library' else 0
        seconds=float(np.clip(seconds,0,metadata['duration']))
        frames=self.index(folder)
        if not frames:raise ValueError('该素材没有可回放的动作帧')
        # The timeline displays and saves these exact discrete recorded samples.
        at=max(0,int(np.searchsorted([row[0] for row in frames],seconds+offset+1e-9,side='right')-1))
        timestamp,path=frames[at]
        with self.lock,np.load(path) as raw:
            if not bool(raw['detected']):return {'detected':False,'time':timestamp-offset,'sequence':str(path.stem)}
            if 'scene_vertices' in raw:
                vertices=raw['scene_vertices'];faces=raw['scene_faces'];joints=raw['soma_joints_camera']
            else:
                import torch
                if self.body is None:
                    from gem.pose.geometry.body import BodyGeometry
                    packed=raw['soma_scale_params'].shape[-1]==57
                    self.body=BodyGeometry(ROOT/'assets/soma',device='cpu',scale_parameterization='packed' if packed else 'local56').eval()
                parameters={key.removeprefix('soma_'):torch.from_numpy(raw[key].copy())[None] for key in ('soma_body_pose','soma_global_orient','soma_identity_coeffs','soma_scale_params')}
                with torch.inference_mode():
                    geometry=self.body(parameters,transl=torch.from_numpy(raw['soma_camera_translation'].copy())[None])
                vertices=geometry['vertices'][0].numpy();joints=geometry['joints'][0].numpy();faces=self.body.faces.cpu().numpy()
            robot=self.robot(raw['holo_qpos']);position=self.robot(raw['position_ik_qpos'])
            correction=raw['camera_rotation'];robot.update(human_root=joints[0].tolist(),camera_rotation=correction.tolist(),imu_compensated=True)
            simulation=None
            if 'sequence' in raw:
                sample=folder/'simulation'/f"{int(raw['sequence'])}.npz"
                if sample.exists():
                    with np.load(sample) as stored:simulation=self.robot(stored['qpos'],physics=True)
            return {'detected':True,'sequence':str(path.stem),'frame_id':str(raw['frame_id']),'time':timestamp-offset,
                    'vertices':vertices.tolist(),'faces':faces.tolist(),'robot':robot,'position_robot':position,
                    'simulation':simulation,'timings':{},'elapsed_ms':0,'recorded':True}

playback=MotionPlayback()
