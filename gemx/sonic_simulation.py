"""Local MuJoCo-only Sonic 58398 tracking of live 23DoF references."""
import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation, Slerp
import yaml

ROOT = Path(__file__).resolve().parent
POLICY = ROOT.parent / 'hri/supermimic_mj/deploy_robot/policy'


class SonicSimulation:
    def __init__(self):
        self.config = yaml.safe_load((POLICY / 'deploy.yaml').read_text())
        self.names = self.config['joint_names']
        xml = ET.parse(ROOT.parent / 'class_presentation/assets/g1_23_rev_physics.xml')
        xml.find('compiler').set('meshdir', str(ROOT.parent/'class_presentation/assets/meshes'))
        option = ET.SubElement(xml.getroot(), 'option', timestep='0.005', integrator='implicitfast', solver='Newton', iterations='10')
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(xml.getroot(), encoding='unicode'))
        self.data = mujoco.MjData(self.model)
        self.joints = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.names]
        self.qindices = self.model.jnt_qposadr[self.joints]
        self.vindices = self.model.jnt_dofadr[self.joints]
        self.q0 = np.array(self.config['default_q'])
        self.kp, self.kd = (np.array(self.config[key]) for key in ('kp', 'kd'))
        self.model.dof_armature[self.vindices] = self.kp / (20*np.pi)**2
        self.effort = np.array([50 if 'ankle' in n else 139 if ('hip_roll' in n or 'knee' in n) else 88 if ('hip' in n or 'waist' in n) else 25 for n in self.names])
        options = ort.SessionOptions(); options.intra_op_num_threads=2; options.inter_op_num_threads=1
        self.policy = ort.InferenceSession(str(POLICY / 'student.onnx'), sess_options=options, providers=['CPUExecutionProvider'])
        self.geoms = [i for i in range(self.model.ngeom) if self.model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH]
        self.assets=[]
        for geom in self.geoms:
            mesh=self.model.geom_dataid[geom];va=self.model.mesh_vertadr[mesh];vn=self.model.mesh_vertnum[mesh];fa=self.model.mesh_faceadr[mesh];fn=self.model.mesh_facenum[mesh]
            self.assets.append({'vertices':self.model.mesh_vert[va:va+vn].tolist(),'faces':self.model.mesh_face[fa:fa+fn].tolist()})
        self.history=deque(maxlen=3000);self.samples=deque(maxlen=100);self.lock=threading.Lock();self.source='robot';self.reset_requested=True
        self.snapshot={'status':'等待实时人体参考','running':False};self.enabled=True
        self.histories=[deque(maxlen=10) for _ in range(5)];self.action=np.zeros(23)
        self.floor_offset=0.

    def poll(self):
        last=None
        while True:
            try:
                with urlopen('http://127.0.0.1:7867/reference',timeout=1) as response: packet=json.load(response)
                if packet.get('sequence')!=last and packet.get('detected') and self.source in packet:
                    last=packet['sequence']
                    q=np.array(packet[self.source]['qpos'],dtype=float)
                    if q.shape!=(30,) or not np.isfinite(q).all():raise ValueError('Invalid reference')
                    with self.lock:self.samples.append((packet['server_time'],q,last))
            except Exception:
                pass
            time.sleep(.01)

    def window(self, now=None):
        with self.lock:samples=list(self.samples)
        if len(samples)<4 or (now is None and time.monotonic()-samples[-1][0]>.35):return None
        start=(time.monotonic()-.35) if now is None else now-.26
        if samples[0][0]>start or samples[-1][0]<start+.18:return None
        times=np.array([row[0] for row in samples]);poses=np.array([row[1] for row in samples])
        query=start+np.arange(10)*.02
        lower=np.clip(np.searchsorted(times,query,side='right')-1,0,len(times)-2);upper=lower+1
        duration=np.maximum(times[upper]-times[lower],1e-4);alpha=(query-times[lower])/duration
        p=poses[lower]*(1-alpha[:,None])+poses[upper]*alpha[:,None]
        p[:,3:7]=Slerp(times,Rotation.from_quat(poses[:,3:7],scalar_first=True))(query).as_quat(scalar_first=True)
        rotation=Rotation.from_quat(p[:,3:7],scalar_first=True)
        velocity=(poses[upper,7:]-poses[lower,7:])/duration[:,None]
        angular=(Rotation.from_quat(poses[lower,3:7],scalar_first=True).inv()*Rotation.from_quat(poses[upper,3:7],scalar_first=True)).as_rotvec()/duration[:,None]
        linear=(poses[upper,:3]-poses[lower,:3])/duration[:,None]
        heading=Rotation.from_euler('z',rotation.as_euler('xyz')[:,2:3])
        p[:,2]+=self.floor_offset
        features=np.concatenate([p[:,7:]-self.q0,velocity,rotation.inv().apply(np.tile([0,0,-1],(10,1))),angular,heading.inv().apply(linear),p[:,2:3]],axis=1)
        return features.astype(np.float32).reshape(1,560),p[0],samples[lower[0]][2]

    def initialize(self,pose):
        mujoco.mj_resetData(self.model,self.data);self.data.qpos[:7]=pose[:7];self.data.qpos[self.qindices]=pose[7:]
        mujoco.mj_forward(self.model,self.data)
        foot=[i for i in range(self.model.ngeom) if self.model.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE and self.model.geom_contype[i]]
        minimum=min(self.data.geom_xpos[i,2]-self.model.geom_size[i,0] for i in foot)
        self.floor_offset=-minimum
        self.data.qpos[2]+=self.floor_offset;mujoco.mj_forward(self.model,self.data)
        self.histories=[deque(maxlen=10) for _ in range(5)];self.action=np.zeros(23);self.reset_requested=False

    def advance_reference(self, goal, reference, sequence):
        started=time.monotonic()
        rotation=Rotation.from_quat(self.data.qpos[3:7],scalar_first=True)
        gravity=rotation.inv().apply([0,0,-1])
        terms=[self.data.qpos[self.qindices]-self.q0,self.data.qvel[self.vindices]-np.array(self.config['default_dq']),self.data.qvel[3:6],gravity,self.action]
        for history,term in zip(self.histories,terms):
            if not history:history.extend([term.copy() for _ in range(10)])
            else:history.append(term.copy())
        obs=np.concatenate([np.concatenate(h) for h in self.histories]).astype(np.float32)[None]
        self.action=self.policy.run(['action'],{'obs':obs,'goal':goal})[0][0]
        if not np.isfinite(self.action).all():raise ValueError('Nonfinite policy output')
        limits=np.array(self.config['joint_limits']);target=np.clip(self.q0+np.array(self.config['action_scale'])*self.action,limits[:,0],limits[:,1])
        for _ in range(4):
            self.data.qfrc_applied[:]=0
            self.data.qfrc_applied[self.vindices]=np.clip(self.kp*(target-self.data.qpos[self.qindices])-self.kd*self.data.qvel[self.vindices],-self.effort,self.effort)
            mujoco.mj_step(self.model,self.data)
        mujoco.mj_forward(self.model,self.data)
        tilt=float(np.arccos(np.clip(-gravity[2],-1,1)));rmse=float(np.sqrt(np.mean((self.data.qpos[self.qindices]-reference[7:])**2)))
        self.snapshot={'status':'Sonic 58398 · MuJoCo','running':True,'reference_sequence':sequence,'source':self.source,'qpos':np.r_[self.data.qpos[:7],self.data.qpos[self.qindices]].tolist(),
                       'positions':self.data.geom_xpos[self.geoms].tolist(),'rotations':self.data.geom_xmat[self.geoms].reshape(-1,3,3).tolist(),
                       'rmse_deg':float(np.degrees(rmse)),'tilt_deg':float(np.degrees(tilt)),'step_ms':round((time.monotonic()-started)*1000,1)}
        if tilt>1.2:self.enabled=False;self.snapshot['status']='仿真倾倒，点击重置重新初始化'
        self.history.append(self.snapshot.copy())

    def run(self):
        deadline=time.monotonic()
        while True:
            started=time.monotonic()
            try:
                window=self.window() if self.enabled else None
                if window is None:
                    self.snapshot={**self.snapshot,'running':False,'status':'等待新鲜参考 / 缓冲约350 ms' if self.enabled else '仿真已暂停'}
                else:
                    goal,reference,sequence=window
                    if self.reset_requested:
                        self.initialize(reference);goal,reference,sequence=self.window()
                    self.advance_reference(goal,reference,sequence)
            except Exception as error:
                self.snapshot={**self.snapshot,'running':False,'status':str(error)}
            deadline+=.02
            if deadline<time.monotonic():deadline=time.monotonic()
            time.sleep(max(0,deadline-time.monotonic()))


simulation=None
class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/frame/'):
            sequence=self.path.rsplit('/',1)[-1]
            snapshot=next((row for row in reversed(list(simulation.history)) if str(row.get('reference_sequence'))==sequence),{'running':False,'status':simulation.snapshot['status']})
        else:snapshot=simulation.assets if self.path=='/assets' else simulation.snapshot
        data=json.dumps(snapshot,separators=(',',':')).encode()
        self.send_response(200);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
    def do_POST(self):
        size=int(self.headers.get('Content-Length',0));request=json.loads(self.rfile.read(size) or b'{}')
        source=request.get('source',simulation.source)
        if source not in ('robot','position_robot'):self.send_error(400);return
        with simulation.lock:
            simulation.source=source;simulation.samples.clear();simulation.floor_offset=0.;simulation.reset_requested=True;simulation.enabled=True
        self.send_response(204);self.end_headers()
    def log_message(self,*args):pass

if __name__=='__main__':
    simulation=SonicSimulation()
    threading.Thread(target=simulation.poll,daemon=True).start();threading.Thread(target=simulation.run,daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1',7868),Handler).serve_forever()
