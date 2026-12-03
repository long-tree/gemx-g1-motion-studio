"""Phone camera frame inference with a resident GEM-X Body Pose model."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
from motion_playback import playback
from offline_recording import OfflineRecordings
from collections import deque
from urllib.request import urlopen, Request
import json
from pathlib import Path
import threading
import time
import cv2
import numpy as np
import torch
from gem.inference.pose import load_predictor
from gem.common.detectors import YOLOXONNX
from realtime_retarget import G1Retargeter
from realtime_position_ik import PositionIKRetargeter
from motion_recording import recorder, RECORDINGS, LIBRARY

lock = threading.Lock()
torch.set_num_threads(4)
cv2.setNumThreads(2)
torch.backends.cuda.matmul.allow_tf32 = True
state = {}
latest = {}
sequence = 0
fixed_vertical = True
latest_json = b'{}'
frame_history = deque(maxlen=60)
frame_times = deque(maxlen=60)


def infer(image, camera_rotation=None, calibration_id=None, high_precision=False, freeze_lower=False, fixed_z=None):
    fixed_z = fixed_vertical if fixed_z is None else fixed_z
    timings = {}
    mark = time.perf_counter()
    if not state:
        state['predictor'], _ = load_predictor('weights/body_s240000.ckpt', task='body', release='body', soma_assets='assets/soma', device='cuda')
        import onnxruntime as ort
        ort.preload_dlls()
        state['retargeter'] = G1Retargeter()
        state['position_ik'] = PositionIKRetargeter()
        def capture_geometry(module, inputs, output):
            state['soma_transforms'] = output['transforms'].detach()
        state['predictor'].geometry.body_model.register_forward_hook(capture_geometry)
        state['detector'] = YOLOXONNX('weights/yolox_humanart.onnx', device='cuda', num_threads=4)
    timings['load_ms'] = round((time.perf_counter()-mark)*1000,1)
    mark = time.perf_counter()
    boxes, scores = state['detector'].detect(image)
    timings['detect_ms'] = round((time.perf_counter()-mark)*1000,1)
    if len(boxes):
        previous_box = state.get('person_box')
        selected = int(np.argmax(scores))
        reacquired = time.monotonic() - state.get('person_seen', 0) > .75
        if previous_box is not None and not reacquired:
            low = np.maximum(boxes[:, :2], previous_box[:2])
            high = np.minimum(boxes[:, 2:], previous_box[2:])
            intersection = np.maximum(high-low, 0).prod(axis=1)
            areas = np.maximum(boxes[:, 2:]-boxes[:, :2], 0).prod(axis=1)
            old_area = np.maximum(previous_box[2:]-previous_box[:2], 0).prod()
            overlaps = intersection / np.maximum(areas+old_area-intersection, 1e-6)
            if overlaps.max() > .15:
                selected = int(overlaps.argmax())
            else:
                reacquired = True
        if reacquired:
            state['retargeter'].new_subject = True
            state['position_ik'].new_subject = True
        xyxy = boxes[selected]
        state['person_box'] = xyxy.copy()
        state['person_seen'] = time.monotonic()
        center = (xyxy[:2] + xyxy[2:]) / 2
        side = float(max(xyxy[2:] - xyxy[:2])) * 1.2
        box = np.array([[center[0], center[1], side]], dtype=np.float32)
        height, width = image.shape[:2]
        focal = float(max(width, height))
        intrinsics = torch.tensor([[focal, 0, width/2], [0, focal, height/2], [0, 0, 1]], dtype=torch.float32)
        torch.cuda.synchronize()
        mark = time.perf_counter()
        with torch.inference_mode(), torch.autocast(device_type='cuda', dtype=torch.bfloat16, enabled=not high_precision):
            prediction = state['predictor'].predict(cv2.cvtColor(image, cv2.COLOR_BGR2RGB), torch.from_numpy(box).float(), intrinsics)
        torch.cuda.synchronize()
        timings['pose_ms'] = round((time.perf_counter()-mark)*1000,1)
        mark = time.perf_counter()
        vertices = prediction.vertices_camera[0].detach().cpu().numpy()
        if 'faces' not in state:
            state['faces'] = prediction.faces[0].detach().cpu().numpy()
            state['faces_list'] = state['faces'].tolist()
            indices, remapped = np.unique(state['faces'][::12], return_inverse=True)
            state['overlay_indices'] = indices
            state['overlay_faces'] = remapped.reshape(-1, 3).tolist()
        faces = state['faces']
        camera = prediction.intrinsics[0].detach().cpu().numpy() if prediction.intrinsics is not None else intrinsics.numpy()
        projected = vertices @ camera.T
        valid = projected[:, 2] > 0.05
        pixels = projected[:, :2] / np.maximum(projected[:, 2:], 0.05)
        overlay_pixels = np.clip(pixels[state['overlay_indices']], -10000, 10000).astype(np.int32)
        timings['geometry_copy_ms'] = round((time.perf_counter()-mark)*1000,1)
        mark = time.perf_counter()
        robot = state['retargeter'].update(prediction.joints_camera[0].detach().cpu().numpy(), state['soma_transforms'][0].cpu().numpy(), camera_rotation, calibration_id, freeze_lower, fixed_z)
        timings['retarget_ms'] = round((time.perf_counter()-mark)*1000,1)
        mark = time.perf_counter()
        position_robot = state['position_ik'].update(prediction.joints_camera[0].detach().cpu().numpy(), camera_rotation, calibration_id, freeze_lower, fixed_z)
        timings['position_ik_ms'] = round((time.perf_counter()-mark)*1000,1)
        motion = {}
        if high_precision or recorder.status()['status'] == 'recording':
            motion = {'soma_'+key: value[0].detach().float().cpu().numpy() for key,value in prediction.parameters.items()}
            motion['soma_camera_translation'] = prediction.camera_translation[0].detach().float().cpu().numpy()
            motion['freeze_lower'] = np.asarray(freeze_lower)
            motion['fixed_z'] = np.asarray(fixed_z)
            motion['scene_vertices'] = vertices.copy()
            motion['scene_faces'] = faces.copy()
            motion['soma_joints_camera'] = prediction.joints_camera[0].detach().float().cpu().numpy()
        return {'_record_motion': motion, 'position_robot': position_robot, 'robot': robot, 'timings': timings, 'detected': True, 'vertices': vertices.round(5).tolist(),
                'faces': state['faces_list'], 'pixels': overlay_pixels.tolist(),
                'overlay_faces': state['overlay_faces']}
    return {'timings': timings, 'detected': False, 'vertices': [], 'faces': [], 'pixels': [], 'overlay_faces': []}



offline=OfflineRecordings(infer,lock,state)

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = self.path.split('?')[0]
        if path == '/anchor':
            data=json.dumps({'fixed_z':fixed_vertical}).encode();kind='application/json'
        elif path in ('/recordings', '/recordings.html'):
            self.send_response(302);self.send_header('Location','/');self.end_headers();return
        elif path == '/realtime_viewer.js':
            data=Path('realtime_viewer.js').read_bytes();kind='text/javascript'
        elif path == '/playback/index':
            query=parse_qs(urlparse(self.path).query);identifier=query.get('id',[''])[0];root=LIBRARY if query.get('kind',['recordings'])[0]=='library' else RECORDINGS;folder=(root/identifier).resolve()
            if folder.parent!=root.resolve():self.send_error(400);return
            try:
                metadata=json.loads((folder/'metadata.json').read_text());offset=metadata.get('start',0) if root==LIBRARY else 0
                data=json.dumps({'timestamps':[t-offset for t,_ in playback.index(folder)],'duration':metadata['duration']}).encode();kind='application/json'
            except Exception:self.send_error(404);return
        elif path == '/playback/frame':
            try:
                query=parse_qs(urlparse(self.path).query)
                result=playback.frame(query['id'][0],float(query.get('time',['0'])[0]),query.get('kind',['recordings'])[0])
                data=json.dumps(result,separators=(',',':')).encode();kind='application/json'
            except Exception as error:
                data=json.dumps({'error':str(error)},ensure_ascii=False).encode();self.send_response(400);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data);return
        elif path == '/api/recordings':
            data=json.dumps(recorder.listing(),ensure_ascii=False).encode();kind='application/json'
        elif path.startswith('/media/'):
            parts=path.split('/')
            roots={'recordings':RECORDINGS,'library':LIBRARY}
            if len(parts)!=5 or parts[2] not in roots or parts[4] not in ('video.mp4','motion.npz','metadata.json'):
                self.send_error(404);return
            root=roots[parts[2]].resolve();file=(root/parts[3]/parts[4]).resolve()
            if not file.is_relative_to(root) or not file.is_file():self.send_error(404);return
            size=file.stat().st_size;start=0;end=size-1
            range_header=self.headers.get('Range')
            if range_header:
                try:
                    first,last=range_header.removeprefix('bytes=').split('-')
                    if not first:start=max(0,size-int(last))
                    else:start=int(first);end=min(end,int(last)) if last else end
                    if not 0<=start<=end<size:raise ValueError()
                except ValueError:self.send_error(416);return
            self.send_response(206 if range_header else 200)
            self.send_header('Content-Type','video/mp4' if file.suffix=='.mp4' else 'application/octet-stream')
            self.send_header('Accept-Ranges','bytes');self.send_header('Content-Length',str(end-start+1))
            if range_header:self.send_header('Content-Range',f'bytes {start}-{end}/{size}')
            self.end_headers()
            with file.open('rb') as stream:
                stream.seek(start);remaining=end-start+1
                while remaining:
                    block=stream.read(min(65536,remaining))
                    if not block:break
                    self.wfile.write(block);remaining-=len(block)
            return
        elif path in ('/sim/state', '/sim/assets') or path.startswith('/sim/frame/'):
            try:
                with urlopen('http://127.0.0.1:7868/'+path.removeprefix('/sim/'),timeout=2) as response:data=response.read()
            except Exception:
                data=json.dumps({'running':False,'status':'MuJoCo 仿真未启动'}).encode()
            kind='application/json'
        elif path == '/reference':
            snapshot=latest
            data=json.dumps({key:value for key,value in snapshot.items() if key in ('sequence','server_time','detected','robot','position_robot')},separators=(',',':')).encode()
            kind='application/json'
        elif path.startswith('/frame/'):
            wanted=path.rsplit('/',1)[-1]
            data=next((encoded for number,encoded in reversed(list(frame_history)) if str(number)==wanted),b'{}')
            kind='application/json'
        elif path == '/display':
            cutoff=time.monotonic()-.4
            number=next((number for stamp,number in reversed(list(frame_times)) if stamp<=cutoff),None)
            data=next((encoded for candidate,encoded in reversed(list(frame_history)) if candidate==number),b'{}')
            kind='application/json'
        elif path == '/latest':
            snapshot = latest
            after = self.path.split('after=')[-1] if 'after=' in self.path else ''
            data = b'{}' if str(snapshot.get('sequence', '')) == after else latest_json
            kind = 'application/json'
        elif path == '/robot':
            data = json.dumps(state['retargeter'].asset if 'retargeter' in state else playback.assets()).encode()
            kind = 'application/json'
        elif path == '/app.apk':
            data = Path('phone-app/GEM-X动作重建.apk').read_bytes()
            kind = 'application/vnd.android.package-archive'
        elif path in ('/three.module.js', '/OrbitControls.js'):
            data = (Path('../genmo/web/vendor') / path[1:]).read_bytes()
            kind = 'text/javascript'
        elif path == '/':
            data = Path('realtime.html').read_bytes()
            kind = 'text/html; charset=utf-8'
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        global fixed_vertical
        if self.path == '/anchor':
            request=json.loads(self.rfile.read(min(int(self.headers.get('Content-Length',0)),1024)) or b'{}')
            fixed_vertical=bool(request.get('fixed_z',True))
            self.send_response(204);self.end_headers();return
        if self.path == '/record/upload':
            try:
                result=offline.receive(self.rfile,int(self.headers.get('Content-Length',0)),self.headers.get('X-Capture-Id'))
                data=json.dumps(result,ensure_ascii=False).encode();self.send_response(202)
            except Exception as error:
                data=json.dumps({'error':str(error)},ensure_ascii=False).encode();self.send_response(400)
            self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data);return
        if self.path in ('/record/start','/record/stop','/library/save'):
            try:
                length=int(self.headers.get('Content-Length',0))
                if length>8192:raise ValueError('请求过大')
                request=json.loads(self.rfile.read(length) or b'{}')
                result=recorder.start() if self.path=='/record/start' else recorder.stop() if self.path=='/record/stop' else recorder.export(request)
                data=json.dumps(result,ensure_ascii=False).encode();self.send_response(200)
            except Exception as error:
                data=json.dumps({'error':str(error)},ensure_ascii=False).encode();self.send_response(400)
            self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data);return
        if self.path == '/sim/reset':
            body=self.rfile.read(min(int(self.headers.get('Content-Length',0)),4096))
            try:
                with urlopen(Request('http://127.0.0.1:7868/reset',data=body,headers={'Content-Type':'application/json'}),timeout=2) as response:response.read()
                self.send_response(204);self.end_headers()
            except Exception:self.send_error(503)
            return
        try:
            size = int(self.headers.get('Content-Length', 0))
            if offline.busy.is_set():
                raise ValueError('高精度视频正在离线重建，完成后可继续实时采集')
            if self.path != '/frame' or not 0 < size <= 5 * 1024 * 1024:
                raise ValueError('Invalid frame request')
            image = cv2.imdecode(np.frombuffer(self.rfile.read(size), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError('Invalid JPEG')
            if self.headers.get('X-Rotate') == '90':
                image = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
            started = time.monotonic()
            global latest, sequence, latest_json
            frame_id = self.headers.get('X-Frame-Id', '')
            camera_rotation = None
            rotation_header = self.headers.get('X-Camera-Rotation')
            if rotation_header:
                camera_rotation = np.asarray([float(value) for value in rotation_header.split(',')]).reshape(3, 3)
                if not np.isfinite(camera_rotation).all() or not np.allclose(camera_rotation.T @ camera_rotation, np.eye(3), atol=.02) or np.linalg.det(camera_rotation)<.98:
                    raise ValueError('Invalid camera rotation')
            with lock:
                result = infer(image, camera_rotation, self.headers.get('X-Calibration-Id'), freeze_lower=self.headers.get('X-Freeze-Lower')=='1')
                sequence += 1
                result.update(imu_received=camera_rotation is not None,
                              imu_applied=bool(result.get('robot', {}).get('imu_compensated')),
                              camera_rotation=None if camera_rotation is None else camera_rotation.tolist(),
                              frame_id=frame_id, sequence=sequence, server_time=time.monotonic(),
                              width=image.shape[1], height=image.shape[0],
                              elapsed_ms=round((time.monotonic()-started)*1000))
                recorder.capture(image,result,result.pop('_record_motion',{}))
                latest = result
                latest_json = json.dumps({key: value for key, value in result.items() if key not in ('pixels','overlay_faces')}, separators=(',', ':')).encode()
                frame_history.append((sequence,latest_json))
                frame_times.append((result['server_time'],sequence))
            phone_result = {key: result[key] for key in ('frame_id', 'detected', 'pixels', 'overlay_faces', 'elapsed_ms')}
            data = json.dumps(phone_result, separators=(',', ':')).encode()
            print('FRAME', frame_id, result['timings'], 'total_ms',result['elapsed_ms'],'bytes',len(data),flush=True)
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
        except Exception as error:
            import traceback
            traceback.print_exc()
            data = str(error).encode()
            self.send_response(500)
            self.send_header('Content-Type', 'text/plain; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


if __name__ == '__main__':
    ThreadingHTTPServer(('0.0.0.0', 7867), Handler).serve_forever()
