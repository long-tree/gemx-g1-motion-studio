"""High-frame-rate phone video ingestion and offline motion reconstruction."""
from collections import deque
from datetime import datetime
import json
from pathlib import Path
import queue
import threading
import time
import uuid
from zipfile import ZipFile
import cv2
import numpy as np
import torch
from scipy.spatial.transform import Rotation, Slerp
from motion_recording import RECORDINGS, write_json


class OfflineRecordings:
    def __init__(self,infer,gpu_lock,state):
        self.infer=infer;self.gpu_lock=gpu_lock;self.state=state
        self.busy=threading.Event();self.jobs=queue.Queue()
        threading.Thread(target=self.worker,daemon=True).start()
        for path in RECORDINGS.glob('*/metadata.json'):
            info=json.loads(path.read_text())
            if info.get('mode')=='high_quality' and info['status'] in ('interrupted','queued') and (path.parent/'video.mp4').exists():
                info['status']='queued';write_json(path,info);self.jobs.put(path.parent)

    def receive(self,stream,length,identifier=None):
        if length<=0:raise ValueError('视频包为空')
        identifier=uuid.UUID(identifier).hex if identifier else uuid.uuid4().hex
        folder=RECORDINGS/identifier;folder.mkdir(exist_ok=True)
        temporary=folder/('upload-'+uuid.uuid4().hex+'.zip')
        with temporary.open('wb') as output:
            remaining=length
            while remaining:
                block=stream.read(min(1024*1024,remaining))
                if not block:raise ValueError('上传中断，手机可重试')
                output.write(block);remaining-=len(block)
        metadata=folder/'metadata.json'
        if metadata.exists():
            info=json.loads(metadata.read_text())
            if info['status'] in ('queued','processing','ready'):
                temporary.unlink();return info
        try:
            with ZipFile(temporary) as archive:
                for name in ('video.mp4','imu.csv','capture.json'):
                    with archive.open(name) as source,(folder/name).open('wb') as output:
                        while True:
                            block=source.read(1024*1024)
                            if not block:break
                            output.write(block)
            capture=json.loads((folder/'capture.json').read_text())
            info={'id':identifier,'name':datetime.now().astimezone().strftime('%Y-%m-%d %H:%M:%S')+' · 高精度',
                  'mode':'high_quality','status':'queued','frames':0,'duration':0,'dropped':0,'capture':capture}
            write_json(metadata,info);self.jobs.put(folder);return info
        finally:temporary.unlink(missing_ok=True)

    def worker(self):
        while True:
            folder=self.jobs.get();self.busy.set()
            try:self.process(folder)
            except Exception as error:
                path=folder/'metadata.json';info=json.loads(path.read_text());info.update(status='error',error=str(error));write_json(path,info)
                import traceback;traceback.print_exc()
            finally:self.busy.clear();self.jobs.task_done()

    def process(self,folder):
        metadata=folder/'metadata.json';info=json.loads(metadata.read_text());info['status']='processing';write_json(metadata,info)
        capture=cv2.VideoCapture(str(folder/'video.mp4'))
        if not capture.isOpened():raise ValueError('原视频无法解码')
        fps=float(capture.get(cv2.CAP_PROP_FPS));total=int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        if not np.isfinite(fps) or fps<=0:raise ValueError('视频帧率无效')
        info.update(actual_fps=fps,total_frames=total,duration=total/fps)
        frames=folder/'frames';frames.mkdir(exist_ok=True)
        rotations=None
        if (folder/'imu.csv').stat().st_size:
            imu=np.loadtxt(folder/'imu.csv',delimiter=',',ndmin=2)
            unique=np.unique(imu[:,0],return_index=True)[1];imu=imu[np.sort(unique)]
            if len(imu)>=2:rotations=Slerp(imu[:,0],Rotation.from_matrix(imu[:,1:].reshape(-1,3,3)))
        saved_graph=None;old_iterations=None;old_tf32=torch.backends.cuda.matmul.allow_tf32
        try:
            torch.backends.cuda.matmul.allow_tf32=False
            index=0
            while True:
                ok,image=capture.read()
                if not ok:break
                timestamp=float(capture.get(cv2.CAP_PROP_POS_MSEC))/1000
                if timestamp<=0 and index:timestamp=index/fps
                correction=np.eye(3)
                if rotations is not None:correction=rotations(np.clip(timestamp,rotations.times[0],rotations.times[-1])).as_matrix()
                with self.gpu_lock:
                    if 'retargeter' in self.state and old_iterations is None:
                        runner=self.state['retargeter'].runner;saved_graph=runner.graph_capture;old_iterations=runner.ik_iterations;runner.graph_capture=None;runner.ik_iterations=8
                    result=self.infer(image,correction,'offline-'+folder.name,high_precision=True,fixed_z=False,freeze_lower=bool(info.get('capture',{}).get('freeze_lower',False)))
                    if old_iterations is None:
                        runner=self.state['retargeter'].runner;saved_graph=runner.graph_capture;old_iterations=runner.ik_iterations;runner.graph_capture=None;runner.ik_iterations=8
                        result=self.infer(image,correction,'offline-'+folder.name,high_precision=True,fixed_z=False,freeze_lower=bool(info.get('capture',{}).get('freeze_lower',False)))
                    motion=result.pop('_record_motion',{})
                if index==0:
                    info.update(width=image.shape[1],height=image.shape[0],precision='FP32',retarget_iterations=8)
                payload={'timestamp':timestamp,'sequence':index,'frame_id':str(index),'detected':result['detected'],
                         'holo_qpos':np.asarray(result.get('robot',{}).get('qpos',[])),
                         'position_ik_qpos':np.asarray(result.get('position_robot',{}).get('qpos',[])),
                         'camera_rotation':correction,**motion}
                np.savez_compressed(frames/f'{index:08d}.npz',**payload)
                index+=1;info['frames']=index
                if index%10==0:write_json(metadata,info)
            if not index:raise ValueError('视频没有有效帧')
            info['frames']=index;info['duration']=index/fps;info['stage']='Sonic 离线追踪';write_json(metadata,info)
            self.simulate(folder,frames,fps)
            info.update(status='ready',stage='完成');write_json(metadata,info)
        finally:
            capture.release();torch.backends.cuda.matmul.allow_tf32=old_tf32
            if old_iterations is not None:
                runner=self.state['retargeter'].runner;runner.ik_iterations=old_iterations;runner.graph_capture=saved_graph
            if 'retargeter' in self.state:self.state['retargeter'].new_subject=True
            if 'position_ik' in self.state:self.state['position_ik'].new_subject=True
            self.state.pop('person_box',None);self.state.pop('person_seen',None)

    def simulate(self,folder,frames,fps):
        from sonic_simulation import SonicSimulation
        simulator=SonicSimulation();directory=folder/'simulation';directory.mkdir(exist_ok=True)
        rows=[]
        for path in sorted(frames.glob('*.npz')):
            with np.load(path) as frame:
                if bool(frame['detected']):rows.append((float(frame['timestamp']),frame['holo_qpos'].copy(),int(frame['sequence'])))
        if len(rows)<4:return
        # Process independent visible segments rather than bridging long detection gaps.
        segments=[];segment=[]
        for row in rows:
            if segment and row[0]-segment[-1][0]>.35:segments.append(segment);segment=[]
            segment.append(row)
        if segment:segments.append(segment)
        for segment in segments:
            if len(segment)<4:continue
            simulator.floor_offset=0;simulator.reset_requested=True
            padded=segment+[(segment[-1][0]+.2,segment[-1][1],segment[-1][2])]
            simulator.samples=deque(padded)
            simulator.initialize(segment[0][1])
            for timestamp in np.arange(segment[0][0],segment[-1][0]+.001,.02):
                window=simulator.window(now=timestamp+.26)
                if window is None:continue
                goal,reference,sequence=window
                simulator.advance_reference(goal,reference,sequence)
                np.savez_compressed(directory/f'{sequence}.npz',qpos=np.asarray(simulator.snapshot['qpos']))
            available=sorted((int(path.stem),path) for path in directory.glob('*.npz'))
            segment_available=[row for row in available if segment[0][2]<=row[0]<=segment[-1][2]]
            if segment_available:
                keys=np.asarray([row[0] for row in segment_available])
                for _,_,frame_id in segment:
                    target=directory/f'{frame_id}.npz'
                    if not target.exists():
                        nearest=max(0,int(np.searchsorted(keys,frame_id,side='right')-1))
                        with np.load(segment_available[nearest][1]) as previous:np.savez_compressed(target,qpos=previous['qpos'])
