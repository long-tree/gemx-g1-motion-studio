import * as THREE from 'three';
import {OrbitControls} from '/OrbitControls.js';

const element = id => document.getElementById(id);
const scene = new THREE.Scene();
scene.background = new THREE.Color('#101827');
const camera = new THREE.PerspectiveCamera(45, innerWidth / innerHeight, .01, 100);
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
document.body.append(renderer.domElement);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xe1efff, 0x223344, 2));
const light = new THREE.DirectionalLight(0xffffff, 3);
light.position.set(3, 4, 5);
scene.add(light);
scene.add(new THREE.GridHelper(10, 40, 0x475569, 0x243044));
const humanGeometry = new THREE.BufferGeometry();
const human = new THREE.Mesh(humanGeometry, new THREE.MeshStandardMaterial({color: 0x70c9c0, roughness: .65, side: THREE.DoubleSide}));
human.frustumCulled = false;
human.visible = false;
scene.add(human);

function robotGroup(offset, color) {
    const group = new THREE.Group();
    group.matrixAutoUpdate = false;
    group.matrix.set(0, -1, 0, offset, 0, 0, 1, 0, -1, 0, 0, 0, 0, 0, 0, 1);
    group.visible = false;
    scene.add(group);
    return {group, color, meshes: []};
}
const holo = robotGroup(0, 0x90b8f0);
const positionIK = robotGroup(1.6, 0xf0b46a);
const sonic = robotGroup(3.2, 0xc7a0ef);
let assetsReady = false;

async function request(url, options) {
    const response = await fetch(url, options);
    if (response.status === 204) return {};
    const data = await response.json();
    if (!response.ok) throw Error(data.error || `请求失败 ${response.status}`);
    return data;
}
async function loadAssets() {
    if (assetsReady) return;
    const [reference, physics] = await Promise.all([request('/robot'), request('/sim/assets')]);
    if (!Array.isArray(reference) || !reference.length || !Array.isArray(physics)) return;
    for (const [actor, assets] of [[holo, reference], [positionIK, reference], [sonic, physics]]) {
        if (actor.meshes.length) continue;
        for (const asset of assets) {
            const geometry = new THREE.BufferGeometry();
            geometry.setAttribute('position', new THREE.Float32BufferAttribute(asset.vertices.flat(), 3));
            geometry.setIndex(asset.faces.flat());
            geometry.computeVertexNormals();
            const mesh = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({color: actor.color, metalness: .2, roughness: .55}));
            mesh.matrixAutoUpdate = false;
            actor.group.add(mesh);
            actor.meshes.push(mesh);
        }
    }
    assetsReady = sonic.meshes.length > 0;
}
let fixedHumanAnchor = true;
let humanOrigin = null;
element('fixed-anchor').onchange = async () => {
    fixedHumanAnchor = element('fixed-anchor').checked;
    try { await request('/anchor', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({fixed_z:fixedHumanAnchor})}); } catch (error) { message(error.message); }
    humanOrigin = null;
    clearDisplayFilters();
    shown = '';
    lastLiveTime = -Infinity;
};
let smoothingStrength = 0;
let humanFilter = null;
let humanFilterTime = 0;
function clearDisplayFilters() {
    humanFilter = null;
    humanFilterTime = 0;
    for (const actor of [holo, positionIK, sonic]) actor.filterTime = 0;
}
element('smoothing').oninput = () => {
    smoothingStrength = Number(element('smoothing').value);
    element('smoothing-value').textContent = smoothingStrength ? `${smoothingStrength}% · 时间常数 ${smoothingStrength * 3} ms` : '关闭';
    clearDisplayFilters();
};
function filterWeight(previousTime, now) {
    if (mode !== 'live' || smoothingStrength === 0 || !previousTime || now - previousTime > 500) return 1;
    return 1 - Math.exp(-(now - previousTime) / (smoothingStrength * 3));
}
const poseMatrix = new THREE.Matrix4();
const targetPosition = new THREE.Vector3();
const targetRotation = new THREE.Quaternion();
const unitScale = new THREE.Vector3(1, 1, 1);
function showRobot(actor, pose) {
    actor.group.visible = Boolean(pose?.positions);
    if (!pose?.positions) return;
    const now = performance.now();
    const weight = filterWeight(actor.filterTime, now);
    actor.filterTime = now;
    pose.positions.forEach((p, index) => {
        const mesh = actor.meshes[index];
        if (!mesh) return;
        const r = pose.rotations[index];
        poseMatrix.set(r[0][0], r[0][1], r[0][2], p[0], r[1][0], r[1][1], r[1][2], p[1], r[2][0], r[2][1], r[2][2], p[2], 0, 0, 0, 1);
        targetPosition.set(p[0], p[1], p[2]);
        targetRotation.setFromRotationMatrix(poseMatrix);
        mesh.position.lerp(targetPosition, weight);
        mesh.quaternion.slerp(targetRotation, weight);
        mesh.matrix.compose(mesh.position, mesh.quaternion, unitScale);
        mesh.matrixWorldNeedsUpdate = true;
    });
}
function showScene(data, simulation) {
    human.visible = Boolean(data.detected);
    if (!data.detected) {
        for (const actor of [holo, positionIK, sonic]) actor.group.visible = false;
        return;
    }
    const root = data.robot.human_root;
    const rotation = data.robot.camera_rotation || [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    if (!humanOrigin) humanOrigin = rotation.map(row => row[0] * root[0] + row[1] * root[1] + row[2] * root[2]);
    const translationRoot = root;
    const rootWorld=rotation.map(row=>row[0]*root[0]+row[1]*root[1]+row[2]*root[2]);
    const positions = new Float32Array(data.vertices.length * 3);
    data.vertices.forEach((v, index) => {
        const d = [v[0] - translationRoot[0], v[1] - translationRoot[1], v[2] - translationRoot[2]];
        const p = rotation.map(row => row[0] * d[0] + row[1] * d[1] + row[2] * d[2]);
        if (!fixedHumanAnchor) p[1] += rootWorld[1]-humanOrigin[1];
        positions[index * 3] = p[0] - 1.6;
        positions[index * 3 + 1] = -p[1] + .793;
        positions[index * 3 + 2] = -p[2];
    });
    const now = performance.now();
    const weight = filterWeight(humanFilterTime, now);
    if (!humanFilter || humanFilter.length !== positions.length || weight === 1) humanFilter = positions;
    else for (let index = 0; index < positions.length; ++index) humanFilter[index] += weight * (positions[index] - humanFilter[index]);
    humanFilterTime = now;
    humanGeometry.setAttribute('position', new THREE.BufferAttribute(humanFilter, 3));
    if (!humanGeometry.index || humanGeometry.index.count !== data.faces.length * 3) humanGeometry.setIndex(data.faces.flat());
    humanGeometry.computeVertexNormals();
    showRobot(holo, data.robot);
    showRobot(positionIK, data.position_robot);
    if (simulation?.positions) showRobot(sonic, simulation);
}
function center() {
    controls.target.set(.8, .85, 0);
    camera.position.set(.8, 1.4, 8.5);
    controls.update();
}
element('reset').onclick = center;
center();

let mode = 'live';
let selected = null;
let timestamps = [];
let duration = 0;
let currentFrame = 0;
let displayedFrame = -1;
let startFrame = 0;
let endFrame = 0;
let playing = false;
let clipPreview = false;
let playStarted = 0;
let playOffset = 0;
let generation = 0;
let shown = '';
let lastLiveTime = -Infinity;
let listing = {recordings: [], library: []};
const frameCache = new Map();
function message(text) { element('message').textContent = text; }
function clipEnd() { return timestamps[endFrame + 1] ?? duration; }
function updateTimeline() {
    element('timeline').value = currentFrame;
    element('time').textContent = `${(timestamps[currentFrame] || 0).toFixed(2)} / ${duration.toFixed(2)} s · 帧 ${currentFrame + 1}`;
    element('range').textContent = timestamps.length ? `${timestamps[startFrame].toFixed(2)} – ${clipEnd().toFixed(2)} s` : '未选择片段';
}
function seek(index) {
    playing = false;
    element('play').textContent = '播放';
    currentFrame = Math.max(0, Math.min(timestamps.length - 1, index));
    updateTimeline();
}
function setPlaybackEnabled(enabled) {
    for (const id of ['play', 'timeline', 'previous', 'next', 'mark-start', 'mark-end', 'preview', 'save']) element(id).disabled = !enabled;
}
async function selectTake(id, kind) {
    if (!id) return;
    const token = ++generation;
    mode = 'loading';
    humanOrigin = null;
    clearDisplayFilters();
    playing = false;
    setPlaybackEnabled(false);
    message('正在加载动作时间轴…');
    try {
        const info = await request(`/playback/index?id=${encodeURIComponent(id)}&kind=${kind}`);
        if (token !== generation) return;
        if (!info.timestamps.length) throw Error('这段素材没有动作帧');
        selected = {...listing[kind].find(item => item.id === id), kind};
        timestamps = info.timestamps;
        duration = info.duration;
        currentFrame = startFrame = 0;
        displayedFrame = -1;
        endFrame = timestamps.length - 1;
        element('timeline').max = endFrame;
        element('timeline').value = 0;
        element('name').value = selected.name;
        mode = 'playback';
        shown = '';
        frameCache.clear();
        setPlaybackEnabled(true);
        updateTimeline();
        message('拖动时间轴查看四个角色，在当前画面设起点和终点。');
    } catch (error) {
        if (token !== generation) return;
        mode = 'live';
        message(error.message);
    }
}
element('take').onchange = () => selectTake(element('take').value, 'recordings');
element('library').onchange = () => selectTake(element('library').value, 'library');
element('live').onclick = () => {
    ++generation;
    mode = 'live';
    humanOrigin = null;
    clearDisplayFilters();
    lastLiveTime = -Infinity;
    playing = false;
    shown = '';
    selected = null;
    element('take').value = '';
    element('library').value = '';
    setPlaybackEnabled(false);
    message('实时画面');
};
element('timeline').oninput = () => seek(Number(element('timeline').value));
element('previous').onclick = () => seek(currentFrame - 1);
element('next').onclick = () => seek(currentFrame + 1);
element('mark-start').onclick = () => { if (displayedFrame < 0) return; startFrame = displayedFrame; endFrame = Math.max(endFrame, startFrame); updateTimeline(); };
element('mark-end').onclick = () => { if (displayedFrame < 0) return; endFrame = displayedFrame; startFrame = Math.min(startFrame, endFrame); updateTimeline(); };
function play(preview) {
    if (playing) { seek(currentFrame); return; }
    clipPreview = preview;
    if (preview) currentFrame = startFrame;
    else if (currentFrame === timestamps.length - 1) currentFrame = 0;
    playing = true;
    playStarted = performance.now();
    playOffset = timestamps[currentFrame];
    element('play').textContent = '暂停';
}
element('play').onclick = () => play(false);
element('preview').onclick = () => { playing = false; play(true); };
element('save').onclick = async () => {
    if (!selected) return;
    const offset = selected.kind === 'library' ? selected.start || 0 : 0;
    const payload = {id: selected.source_recording || selected.id, start: timestamps[startFrame] + offset, end: clipEnd() + offset, name: element('name').value, source: element('save-source').value};
    element('save').disabled = true;
    message('正在保存所选动作片段…');
    try {
        await request('/library/save', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(payload)});
        message('动作已保存到统一动作库，可在“动作库”中原地回放。');
        await refreshListing();
    } catch (error) { message(error.message); }
    finally { element('save').disabled = mode !== 'playback'; }
};
async function resetSimulation() {
    try {
        await request('/sim/reset', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({source: element('sim-source').value})});
    } catch (error) { message(error.message); }
}
element('sim-reset').onclick = resetSimulation;
element('sim-source').onchange = resetSimulation;

let pendingRecording = null;
function options(id, items, placeholder) {
    const select = element(id);
    const value = select.value;
    const signature = JSON.stringify(items.map(item => [item.id, item.status, item.frames]));
    if (select.dataset.signature === signature) return;
    select.dataset.signature = signature;
    select.replaceChildren(new Option(placeholder, ''));
    for (const item of items) {
        const option = new Option(item.name + (item.status !== 'ready' ? ` · ${item.status === 'processing' ? `离线处理 ${item.frames}/${item.total_frames || '?'} 帧` : item.status}` : ''), item.id);
        option.disabled = item.status !== 'ready';
        select.add(option);
    }
    select.value = value;
}
async function refreshListing() {
    try {
        listing = await request('/api/recordings');
        const offlineJob = listing.recordings.find(item => item.mode === 'high_quality' && ['queued', 'processing'].includes(item.status));
        if (offlineJob) pendingRecording = offlineJob.id;
        options('take', listing.recordings, '选择录制动作');
        options('library', listing.library, '动作库');
        if (listing.active.status === 'recording') {
            pendingRecording = listing.active.id;
            element('record-status').textContent = `手机录制中 · ${listing.active.duration.toFixed(1)} s`;
        } else {
            element('record-status').textContent = offlineJob ? `高精度 ${offlineJob.stage || '逐帧重建'} · ${offlineJob.frames}/${offlineJob.total_frames || '?'} 帧` : '';
            const completed = listing.recordings.find(item => item.id === pendingRecording && item.status === 'ready');
            if (completed) {
                pendingRecording = null;
                element('take').value = completed.id;
                await selectTake(completed.id, 'recordings');
            }
        }
    } catch (error) { message(error.message); }
}
async function update() {
    const token = generation;
    try {
        await loadAssets();
        if (mode === 'playback') {
            const frameIndex = currentFrame;
            const key = `${selected.kind}:${selected.id}:${frameIndex}`;
            if (key !== shown) {
                let data = frameCache.get(key);
                if (!data) {
                    data = await request(`/playback/frame?id=${selected.id}&kind=${selected.kind}&time=${timestamps[frameIndex]}`);
                    if (token !== generation || mode !== 'playback') return;
                    frameCache.set(key, data);
                    if (frameCache.size > 24) frameCache.delete(frameCache.keys().next().value);
                }
                showScene(data, data.simulation);
                shown = key;
                displayedFrame = frameIndex;
                element('status').textContent = `动作回放 · ${selected.name} · ${data.time.toFixed(2)} s`;
                element('sim-status').textContent = data.simulation ? '回放已记录的 Sonic/MuJoCo 状态' : '该帧没有录到 Sonic 状态';
            }
        } else if (mode === 'live') {
            const data = await request('/display');
            const simulation = await request(data.sequence !== undefined ? '/sim/frame/' + data.sequence : '/sim/state');
            if (token !== generation || mode !== 'live') return;
            if (data.sequence !== undefined && data.server_time > lastLiveTime) {
                if (data.detected) showScene(data, simulation);
                lastLiveTime = data.server_time;
            }
            element('status').textContent = data.detected ? `实时帧 ${data.frame_id} · Holo ${data.timings?.retarget_ms || 0} ms · 位置 IK ${data.timings?.position_ik_ms || 0} ms` : '等待人体入镜';
            element('sim-status').textContent = simulation.status + (simulation.rmse_deg !== undefined ? ` · RMSE ${simulation.rmse_deg.toFixed(1)}° · 倾角 ${simulation.tilt_deg.toFixed(1)}°` : '');
        }
    } catch (error) { message(error.message); }
    finally { setTimeout(update, 50); }
}
function animate() {
    requestAnimationFrame(animate);
    if (playing && mode === 'playback') {
        const time = playOffset + (performance.now() - playStarted) / 1000;
        const last = clipPreview ? endFrame : timestamps.length - 1;
        while (currentFrame < last && timestamps[currentFrame + 1] <= time) ++currentFrame;
        if (time >= (clipPreview ? clipEnd() : duration)) { playing = false; element('play').textContent = '播放'; }
        updateTimeline();
    }
    controls.update();
    renderer.render(scene, camera);
}
addEventListener('resize', () => {
    camera.aspect = innerWidth / innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(innerWidth, innerHeight);
});
request('/anchor').then(settings => {fixedHumanAnchor=settings.fixed_z;element('fixed-anchor').checked=fixedHumanAnchor;}).catch(error=>message(error.message));
refreshListing();
setInterval(refreshListing, 2000);
update();
animate();
