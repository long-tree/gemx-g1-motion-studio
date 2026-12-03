"""Record received camera frames and matching motion into a local editable library."""
from datetime import datetime
import json
from pathlib import Path
import queue
import shutil
import subprocess
import threading
import time
import uuid
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parent
RECORDINGS=ROOT.parent/'outputs/gemx/recordings'
LIBRARY=ROOT.parent/'outputs/gemx/motion_library'
for directory in (RECORDINGS,LIBRARY):directory.mkdir(parents=True,exist_ok=True)


def write_json(path,data):
    temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp');temporary.write_text(json.dumps(data,ensure_ascii=False,indent=2));temporary.replace(path)


class MotionRecorder:
    def __init__(self):
        import yaml
        self.joint_names=yaml.safe_load((ROOT.parent/'hri/supermimic_mj/deploy_robot/policy/deploy.yaml').read_text())['joint_names']
        self.lock=threading.Lock();self.active=None;self.finishing=[];self.queue=queue.Queue(maxsize=64)
        threading.Thread(target=self.worker,daemon=True).start()
        threading.Thread(target=self.poll_simulation,daemon=True).start()
        for folder in RECORDINGS.iterdir():
            metadata=folder/'metadata.json'
            if metadata.exists():
                info=json.loads(metadata.read_text())
                if info['status'] in ('recording','processing'):
                    info.update(status='interrupted',error='服务重启，原始帧保留');write_json(metadata,info)

    def start(self):
        with self.lock:
            if self.active:return self.active['info']
            identifier=uuid.uuid4().hex;folder=RECORDINGS/identifier;(folder/'frames').mkdir(parents=True)
            info={'id':identifier,'name':datetime.now().astimezone().strftime('%Y-%m-%d %H:%M:%S'),'status':'recording','frames':0,'dropped':0,'duration':0}
            write_json(folder/'metadata.json',info)
            self.active={'folder':folder,'info':info,'start':None,'last':None,'counter':0,'sequences':set(),'last_sim':None}
            return info.copy()

    def stop(self):
        with self.lock:
            record=self.active
            if record is None:return {'status':'idle'}
            self.active=None
            record['info']['status']='processing';write_json(record['folder']/'metadata.json',record['info'])
        with self.lock:self.finishing.append(record)
        def finish():
            with self.lock:self.finishing.remove(record)
            self.queue.put(('finish',record,None))
        threading.Timer(.6,finish).start()
        return record['info'].copy()

    def capture(self,image,result,motion):
        with self.lock:
            record=self.active
            if record is None:return
            now=time.monotonic()
            if record['start'] is None:record['start']=now
            elapsed=now-record['start'];index=record['counter'];record['counter']+=1
            record['sequences'].add(result.get('sequence'))
            item={'image':image.copy(),'time':elapsed,'frame_id':str(result.get('frame_id','')),'detected':result['detected'],'motion':motion,
                  'holo':np.array(result.get('robot',{}).get('qpos',[])),
                  'position_ik':np.array(result.get('position_robot',{}).get('qpos',[])),
                  'camera_rotation':np.array(result.get('camera_rotation') if result.get('camera_rotation') is not None else np.eye(3)), 'index':index,'sequence':result.get('sequence')}
            try:self.queue.put_nowait(('frame',record,item))
            except queue.Full:record['info']['dropped']+=1
            record['info']['duration']=elapsed

    def poll_simulation(self):
        from urllib.request import urlopen
        while True:
            try:
                with self.lock:records=([self.active] if self.active else [])+self.finishing.copy()
                if records:
                    with urlopen('http://127.0.0.1:7868/state',timeout=.3) as response:snapshot=json.load(response)
                    if snapshot.get('running') and snapshot.get('qpos'):
                        for record in records:
                            with self.lock:matched=snapshot.get('reference_sequence') in record['sequences']
                            if matched:
                                try:self.queue.put_nowait(('simulation',record,snapshot))
                                except queue.Full:pass
            except Exception:pass
            time.sleep(.03)

    def worker(self):
        while True:
            kind,record,item=self.queue.get()
            try:
                if kind=='frame':
                    path=record['folder']/'frames'/f"{item['index']:08d}"
                    if not cv2.imwrite(str(path.with_suffix('.jpg')),item['image']):raise RuntimeError('视频帧写入失败')
                    payload={'timestamp':item['time'],'sequence':item['sequence'],'frame_id':item['frame_id'],'detected':item['detected'],'holo_qpos':item['holo'],'position_ik_qpos':item['position_ik'],'camera_rotation':item['camera_rotation'],**item['motion']}
                    np.savez_compressed(path.with_suffix('.npz'),**payload)
                    record['info']['frames']+=1
                    if record['info']['frames']%15==0:write_json(record['folder']/'metadata.json',record['info'])
                elif kind=='simulation':
                    directory=record['folder']/'simulation';directory.mkdir(exist_ok=True)
                    np.savez_compressed(directory/f"{item['reference_sequence']}.npz",qpos=np.asarray(item['qpos']))
                else:self.finalize(record)
            except Exception as error:
                record['info'].update(status='error',error=str(error));write_json(record['folder']/'metadata.json',record['info'])
            finally:self.queue.task_done()

    def finalize(self,record):
        folder=record['folder'];frames=sorted((folder/'frames').glob('*.npz'))
        if not frames:raise ValueError('录制中没有收到画面')
        timestamps=[]
        for path in frames:
            with np.load(path) as data:timestamps.append(float(data['timestamp']))
        tail=float(np.median(np.diff(timestamps))) if len(timestamps)>1 else 1/15
        concat=folder/'frames.txt'
        lines=[]
        for index,path in enumerate(frames):
            duration=timestamps[index+1]-timestamps[index] if index+1<len(frames) else tail
            lines.extend([f"file 'frames/{path.stem}.jpg'",f'duration {max(duration,.001):.6f}'])
        lines.append(f"file 'frames/{frames[-1].stem}.jpg'");concat.write_text('\n'.join(lines)+'\n')
        with (folder/'encoding.log').open('w') as log:
            subprocess.run([str(ROOT/'.venv/bin/ffmpeg'),'-y','-f','concat','-safe','0','-i',str(concat),'-vf','fps=30,pad=ceil(iw/2)*2:ceil(ih/2)*2','-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(folder/'video.mp4')],stdout=log,stderr=log,check=True)
        record['info'].update(status='ready',duration=timestamps[-1]+tail)
        write_json(folder/'metadata.json',record['info'])

    def status(self):
        with self.lock:return self.active['info'].copy() if self.active else {'status':'idle'}

    def listing(self):
        def entries(root):
            result=[]
            for path in root.glob('*/metadata.json'):
                try:result.append(json.loads(path.read_text()))
                except (OSError,ValueError):continue
            return sorted(result,key=lambda item:item.get('name',''),reverse=True)
        return {'recordings':entries(RECORDINGS),'library':entries(LIBRARY),'active':self.status()}

    def export(self,request):
        identifier=request['id'];folder=(RECORDINGS/identifier).resolve()
        if not folder.is_relative_to(RECORDINGS.resolve()) or folder.parent!=RECORDINGS.resolve():raise ValueError('素材编号无效')
        info=json.loads((folder/'metadata.json').read_text())
        if info['status']!='ready':raise ValueError('素材仍在处理，请稍后保存')
        start=float(request['start']);end=float(request['end']);name=str(request.get('name','')).strip()
        if not name or len(name)>100:raise ValueError('请输入 1–100 字的动作名称')
        if not np.isfinite([start,end]).all() or not 0<=start<end<=info['duration']+.05:raise ValueError('剪辑时间范围无效')
        source=request.get('source','holo')
        if source not in ('holo','position_ik','sonic'):raise ValueError('请选择有效重映射来源')
        clips=[];times=[];qpos=[];body=[];rotations=[]
        for path in sorted((folder/'frames').glob('*.npz')):
            with np.load(path) as frame:
                timestamp=float(frame['timestamp'])
                if start-1e-9<=timestamp<end-1e-9 and bool(frame['detected']):
                    if source=='sonic':
                        sample=folder/'simulation'/f"{int(frame['sequence'])}.npz" if 'sequence' in frame else None
                        if sample is None or not sample.exists():continue
                        with np.load(sample) as sonic:q=sonic['qpos'].copy()
                    else:q=frame[source+'_qpos']
                    if q.shape!=(30,):continue
                    times.append(timestamp-start);qpos.append(q);rotations.append(frame['camera_rotation']);clips.append(path.name)
                    body.append({key:frame[key].copy() for key in frame.files if key.startswith(('soma_','scene_')) or key in ('holo_qpos','position_ik_qpos','sequence','freeze_lower')})
        if not qpos:raise ValueError('所选片段没有有效人体动作，请调整剪辑范围')
        output=LIBRARY/uuid.uuid4().hex;output.mkdir()
        metadata={'id':output.name,'name':name,'status':'processing','source_recording':identifier,'source':source,'start':start,'end':end,'duration':end-start,'frames':len(qpos),'body_model':'SOMA 0.3.3','robot':'G1 23DoF REV','timestamps':'seconds relative to clip start'}
        try:
            (output/'frames').mkdir();(output/'simulation').mkdir()
            for filename in clips:
                shutil.copy2(folder/'frames'/filename,output/'frames'/filename)
                with np.load(folder/'frames'/filename) as raw:
                    if 'sequence' in raw:
                        sequence=str(int(raw['sequence']));simulation=folder/'simulation'/(sequence+'.npz')
                        if simulation.exists():shutil.copy2(simulation,output/'simulation'/simulation.name)
            arrays={'timestamps':np.asarray(times),'qpos':np.asarray(qpos),'camera_rotation':np.asarray(rotations)}
            common=set.intersection(*(set(row) for row in body)) if body else set()
            arrays.update({key:np.stack([row[key] for row in body]) for key in common if not key.startswith('scene_')})
            arrays['joint_names']=np.asarray(self.joint_names)
            np.savez_compressed(output/'motion.npz',**arrays)
            # Keep exact variable-rate samples and native body parameters for later conversion.
            with (output/'encoding.log').open('w') as log:
                subprocess.run([str(ROOT/'.venv/bin/ffmpeg'),'-y','-ss',str(start),'-i',str(folder/'video.mp4'),'-t',str(end-start),'-an','-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(output/'video.mp4')],stdout=log,stderr=log,check=True)
            metadata['status']='ready';write_json(output/'metadata.json',metadata)
        except Exception:
            shutil.rmtree(output);raise
        return metadata

recorder=MotionRecorder()
