import {setupTcpEditor} from '/shared/tcp_editor.js';
import {createRealtimeControls} from '/shared/realtime_control.js';
import {createControlSession} from '/shared/control_session.js';
import {setupWorkbench} from './workbench.js';
import {setupNavigation} from './navigation.js';

const $ = id => document.getElementById(id);
const RAD = Math.PI / 180;
const fmt = (value, digits = 3) => Number.isFinite(value) ? Number(value).toFixed(digits) : '—';
let state = null;
let info = null;
let viewer = null;
let socket = null;
let connected = false;
let initialized = false;
let lastReceived = 0;
let sampleTimes = [];
let reconnectTimer = null;
let latestFault = '';
let modelRefresh = false;
let modelCheckedAt = 0;
let firstStateReceived;
const firstState = new Promise(resolve => { firstStateReceived = resolve; });

function showNotice(message = '') {
  $('notice').textContent = message;
  $('notice').hidden = !message;
}

function feedback(message, kind = '') {
  $('command-message').textContent = message;
  $('command-feedback').className = `command-feedback ${kind}`;
}

const controlSession = createControlSession(feedback);
const request = controlSession.request;
const realtime = createRealtimeControls({session: controlSession, getState: () => state, feedback});
const updateTcpEditor = setupTcpEditor({request,feedback,quaternion:quaternionFromRPY,rpy:rpyFromQuaternion});

async function command(path, body, message) {
  feedback('正在发送指令…');
  try {
    const result = await request(path, body);
    feedback(message + (Number.isFinite(result.duration) ? ` · 规划 ${result.duration.toFixed(2)} s` : '')
      + (result.id ? ` · ${result.id.slice(0, 8)}` : ''), 'success');
  } catch (error) {
    feedback(error.message, 'error');
  }
}

function quaternionFromRPY([roll, pitch, yaw]) {
  const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
  const cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
  const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
  return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy];
}

function rpyFromQuaternion([x, y, z, w]) {
  return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
    Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))];
}

function fields(container, prefix, names, step) {
  names.forEach((name, index) => {
    const label = document.createElement('label');
    label.textContent = name;
    const input = document.createElement('input');
    input.id = `${prefix}-${index}`;
    input.type = 'number';
    input.step = step;
    input.value = '0';
    input.required = true;
    label.append(input);
    $(container).append(label);
  });
}

function buildJointRows(names, limits) {
  $('joint-inputs').replaceChildren();
  $('telemetry-body').replaceChildren();
  names.forEach((name, i) => {
    const row = document.createElement('div');
    row.className = 'joint-row';
    row.innerHTML = `<label class="joint-name" for="joint-${i}"><i></i>J${i + 1}</label><span class="joint-current" id="current-${i}">—</span><input id="joint-${i}" type="number" step="0.01" value="0" required>`;
    const input = row.querySelector('input');
    input.setAttribute('aria-label', `${name} 目标角度，度`);
    if (Number.isFinite(limits[i]?.lower)) input.min = (Math.ceil(limits[i].lower / RAD * 100) / 100).toString();
    if (Number.isFinite(limits[i]?.upper)) input.max = (Math.floor(limits[i].upper / RAD * 100) / 100).toString();
    $('joint-inputs').append(row);
    const tableRow = document.createElement('tr');
    tableRow.innerHTML = `<td></td><td id="q-${i}">—</td><td id="deg-${i}">—</td><td id="dq-${i}">—</td><td id="tau-${i}">—</td><td><div class="travel"><div class="travel-fill" id="fill-${i}"></div><div class="travel-marker" id="marker-${i}"></div></div></td>`;
    tableRow.firstChild.textContent = name;
    $('telemetry-body').append(tableRow);
  });
}

function setConnected(value, text) {
  connected = value;
  if (!value) realtime.disconnected();
  if (!value && state) {
    state = {...state, connected:false};
    updateWorkbench(state);
  }
  $('connection-dot').className = value ? 'online' : 'error';
  $('connection-text').textContent = text || (value ? '实时连接' : '连接中断');
  document.body.classList.toggle('disconnected', !value);
  const physical = state?.physical_teach || {};
  const faulted = Boolean(state?.errors?.length);
  const recovery = physical.pending || faulted || (state?.enabled && state?.command_ready === false);
  $('enable').disabled = !value || physical.active || (Boolean(state?.enabled) && !recovery) || Boolean(state?.operation?.active);
  $('enable').textContent = recovery ? '恢复控制' : '使能机械臂';
  $('disable').disabled = !value || !state?.enabled || physical.pending;
  const free = Boolean(state?.freedrive?.active);
  const moving = physical.active || free || state?.motion?.status === 'running' || state?.mode?.startsWith('servo_') || state?.operation?.active;
  ['execute-joints', 'execute-tcp', 'execute-arc'].forEach(id => { $(id).disabled = !value || !info || !state?.enabled || moving || faulted; });
  $('freedrive-toggle').disabled = !value || !state?.enabled || !state?.freedrive?.available || (!free && moving) || faulted;
  $('freedrive-toggle').textContent = free ? '退出拖动并保持' : '零力拖动';
  $('freedrive-toggle').setAttribute('aria-pressed', String(free));
  $('freedrive-notice').hidden = !free;
  const ready = value && info && state?.enabled && !moving && !faulted;
  $('control-readiness').dataset.ready = String(Boolean(ready));
  $('control-readiness').textContent = !value ? '连接中断，等待状态恢复' : physical.active ? '物理按钮接管中 · 请用机械臂按钮结束拖动' : physical.pending ? '物理拖动已结束 · 可恢复控制或重新进入零力拖动' : faulted ? '故障已停止 · 排除原因后恢复控制' : free ? '零力拖动中 · 退出后可执行运动' : state?.operation?.active ? '标定进行中，运动控制暂不可用' : moving ? '正在执行运动，可随时停止并保持' : !info ? '已连接，正在读取机器人信息…' : !state?.enabled ? '电机未使能，使能后可执行运动' : '已就绪 · 等待运动指令';
  ['copy-joints', 'copy-tcp', 'copy-arc'].forEach(id => { $(id).disabled = !value; });
}

function copyJoints() {
  state?.positions?.forEach((q, i) => {
    const input = $(`joint-${i}`);
    if (input) input.value = fmt(Math.max(input.min ? Number(input.min) : -Infinity,
      Math.min(input.max ? Number(input.max) : Infinity, q / RAD)), 2);
  });
}

function activePose() { return $('motion-frame')?.value === 'reference' ? state?.tcp_pose_reference : state?.tcp_pose; }
function frameOption() { return state?.frames ? {frame: $('motion-frame').value} : {}; }

function copyTCP() {
  if (!activePose()) return;
  activePose().position.forEach((value, i) => { $(`tcp-p-${i}`).value = fmt(value, 5); });
  rpyFromQuaternion(activePose().orientation).forEach((value, i) => { $(`tcp-r-${i}`).value = fmt(value / RAD, 3); });
}

function copyArc() {
  if (!activePose()) return;
  activePose().position.forEach((value, i) => {
    $(`arc-via-${i}`).value = fmt(value, 5);
    $(`arc-target-${i}`).value = fmt(value, 5);
  });
  rpyFromQuaternion(activePose().orientation).forEach((value, i) => {
    $(`arc-via-r-${i}`).value = fmt(value / RAD, 3);
    $(`arc-target-r-${i}`).value = fmt(value / RAD, 3);
  });
}

function updateState(next) {
  controlSession.observe(next);
  state = next;
  lastReceived = performance.now();
  sampleTimes.push(lastReceived);
  sampleTimes = sampleTimes.filter(t => t > lastReceived - 2000);
  setConnected(next.connected !== false, next.connected === false ? '机器人离线' : undefined);
  const modes = {physical_teach:'物理按钮拖动',physical_teach_released:'等待恢复控制',freedrive:'零力拖动',idle:'等待指令', disabled:'已失能', fault:'故障', movej:'关节运动', trajectory:'轨迹执行', movel:'直线运动', movec:'圆弧运动', servo_joints:'关节实时控制', servo_pose:'TCP 实时控制', servo_twist:'TCP 速度控制'};
  $('robot-mode').textContent = modes[next.mode] || next.mode || (next.enabled ? '已使能' : '待机');
  $('power-state').textContent = next.enabled ? '电机已使能' : '电机未使能';
  $('viewer-state').textContent = `${next.backend === 'hardware' ? 'HARDWARE' : next.backend === 'sim' ? 'SIMULATION' : (next.backend || '').toUpperCase()} · ${next.enabled ? 'ENABLED' : 'STANDBY'}`;
  const motion = next.motion || {};
  $('motion-kind').textContent = modes[motion.kind] || motion.kind || '空闲';
  const motionStatus = {running: '执行中', succeeded: '已完成', completed: '已完成', canceled: '已停止', cancelled: '已停止', failed: '执行失败', aborted: '执行中止', idle: '等待指令'};
  const progress = Number.isFinite(motion.progress) && motion.status === 'running' ? ` · ${(motion.progress * 100).toFixed(0)}%` : '';
  const settling = motion.status === 'running' && motion.progress >= 1;
  const endpointError = Number.isFinite(motion.tcp_position_error) ? ` · TCP 偏差 ${(motion.tcp_position_error * 1000).toFixed(2)} mm` : '';
  $('motion-state').textContent = settling ? '等待停稳' + endpointError : (motionStatus[motion.status] || motion.status || '等待指令') + progress;
  if (next.freedrive?.active) {
    $('motion-kind').textContent = '手动引导';
    $('motion-state').textContent = next.freedrive.confirmed ? '零刚度已确认' : '等待零刚度反馈';
  }
  if (motion.error && motion.error !== latestFault) feedback(motion.error, 'error');
  latestFault = motion.error || '';
  const errors = Array.isArray(next.errors) ? next.errors : next.errors ? [next.errors] : [];
  const notices = errors.map(e => typeof e === 'string' ? e : JSON.stringify(e));
  if (next.physical_teach?.active) {
    notices.unshift('物理按钮拥有控制权，软件运动已中止。再次短按机械臂按钮结束拖动后，可恢复控制；旧运动不会继续。');
  }
  showNotice(notices.join(' · '));

  const limits = info?.joint_limits || [];
  (next.positions || []).forEach((q, i) => {
    if (!$(`q-${i}`)) return;
    $(`q-${i}`).textContent = fmt(q, 4);
    $(`deg-${i}`).textContent = fmt(q / RAD, 2);
    $(`current-${i}`).textContent = fmt(q / RAD, 2);
    $(`dq-${i}`).textContent = fmt(next.velocities?.[i], 4);
    $(`tau-${i}`).textContent = fmt(next.efforts?.[i], 3);
    const lower = limits[i]?.lower ?? -Math.PI;
    const upper = limits[i]?.upper ?? Math.PI;
    const percent = Math.max(0, Math.min(100, (q - lower) / (upper - lower) * 100));
    $(`fill-${i}`).style.width = `${percent}%`;
    $(`marker-${i}`).style.left = `${percent}%`;
  });
  if (next.tcp_pose) {
    ['x', 'y', 'z'].forEach((axis, i) => { $(`tcp-${axis}`).textContent = fmt(next.tcp_pose.position[i], 4); });
    $('tcp-rpy').textContent = rpyFromQuaternion(next.tcp_pose.orientation).map(v => fmt(v / RAD, 1)).join(' / ');
  }
  if (!initialized && next.positions?.length) {
    copyJoints(); copyTCP(); copyArc(); initialized = true;
  }
  updateWorkbench(next, info);
  viewer?.update(next);
  if (viewer?.loadedRevision !== undefined && viewer.loadedRevision !== (next.frames?.model_sha256 || '')) refreshModel();
  realtime.observe(next);
  updateTcpEditor(next);
  if (next.connected !== false) firstStateReceived();
  const time = typeof next.timestamp === 'number' ? new Date(next.timestamp * 1000) : new Date(next.timestamp || Date.now());
  $('telemetry-stamp').textContent = `更新于 ${time.toLocaleTimeString('zh-CN', {hour12: false})}`;
}

async function refreshModel() {
  if (modelRefresh || performance.now() - modelCheckedAt < 1000) return;
  modelRefresh = true;
  modelCheckedAt = performance.now();
  if (viewer.robot) viewer.robot.visible = false;
  try {
    const updated = await request('/api/info');
    const revision = updated.model_sha256 || '';
    if (revision !== (state?.frames?.model_sha256 || '')) return;
    await viewer.load(updated.model_url || '/robot/model.urdf');
    info = updated;
    viewer.angleOffsets = info.angle_offsets || [];
    viewer.loadedRevision = revision;
    realtime.configure(info);
    if (state) viewer.update(state);
  } catch (error) {
    showNotice(`三维模型更新失败：${error.message}`);
  } finally {
    modelRefresh = false;
  }
}

function connect() {
  clearTimeout(reconnectTimer);
  const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  socket = new WebSocket(`${protocol}//${location.host}/ws/state`);
  socket.onmessage = event => {
    try { updateState(JSON.parse(event.data)); }
    catch (error) { showNotice(`状态数据错误：${error.message}`); }
  };
  socket.onclose = () => {
    setConnected(false);
    $('viewer-state').textContent = 'DISCONNECTED';
    $('robot-mode').textContent = '连接中断';
    reconnectTimer = setTimeout(connect, lastReceived ? 1500 : 250);
  };
  socket.onerror = () => socket.close();
}

function readVector(prefix) {
  return [0, 1, 2].map(i => Number($(prefix + '-' + i).value));
}

fields('tcp-position-inputs', 'tcp-p', ['X', 'Y', 'Z'], 'any');
fields('tcp-orientation-inputs', 'tcp-r', ['Roll', 'Pitch', 'Yaw'], 'any');
fields('arc-via-inputs', 'arc-via', ['X', 'Y', 'Z'], 'any');
fields('arc-target-inputs', 'arc-target', ['X', 'Y', 'Z'], 'any');
fields('arc-via-orientation-inputs', 'arc-via-r', ['Roll', 'Pitch', 'Yaw'], 'any');
fields('arc-target-orientation-inputs', 'arc-target-r', ['Roll', 'Pitch', 'Yaw'], 'any');
$('arc-rotate').onchange = () => { $('arc-orientation-fields').hidden = !$('arc-rotate').checked; };
const updateWorkbench = setupWorkbench({request, feedback, state:()=>state, fields, vector:readVector, quaternion:quaternionFromRPY, rpy:rpyFromQuaternion, fmt});
$('motion-frame').onchange = () => {
  const label = $('motion-frame').value === 'reference' ? 'm · 用户参考坐标' : 'm · 基座坐标系';
  ['tcp-position-inputs','arc-via-inputs','arc-target-inputs'].forEach(id => { $(id).previousElementSibling.querySelector('span').textContent = label; });
  copyTCP(); copyArc();
};
buildJointRows(['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'], []);
setConnected(false, '正在连接');

$('enable').onclick = () => command('/api/enable', {}, '机械臂已使能');
$('disable').onclick = () => command('/api/disable', {}, '机械臂已失能');
$('stop').onclick = () => command('/api/stop', {}, '停止并保持指令已发送');
$('freedrive-toggle').onclick = () => command('/api/freedrive', {enabled:!state?.freedrive?.active}, state?.freedrive?.active ? '已退出零力拖动，保持当前位置' : '已进入零力拖动');
$('copy-joints').onclick = copyJoints;
$('copy-tcp').onclick = copyTCP;
$('copy-arc').onclick = copyArc;

setupNavigation();

$('joint-form').onsubmit = event => {
  event.preventDefault();
  if (!connected || !info || !state?.enabled) return;
  const positions = (info?.joint_names || state.joint_names).map((_, i) => Number($(`joint-${i}`).value) * RAD);
  command('/api/movej', {positions, duration: Number($('joint-duration').value)}, '关节目标已提交');
};

$('tcp-form').onsubmit = event => {
  event.preventDefault();
  if (!connected || !info || !state?.enabled) return;
  const pose = {position: readVector('tcp-p'), orientation: quaternionFromRPY(readVector('tcp-r').map(v => v * RAD))};
  command('/api/movel', {pose, ...frameOption(), speed: Number($('tcp-speed').value),
    angular_speed: Number($('tcp-angular-speed').value) * RAD}, '直线轨迹已提交');
};

$('arc-form').onsubmit = event => {
  event.preventDefault();
  if (!connected || !info || !state?.enabled || !state?.tcp_pose) return;
  const orientation = [...activePose().orientation];
  const viaOrientation = $('arc-rotate').checked ? quaternionFromRPY(readVector('arc-via-r').map(v => v * RAD)) : orientation;
  const targetOrientation = $('arc-rotate').checked ? quaternionFromRPY(readVector('arc-target-r').map(v => v * RAD)) : orientation;
  command('/api/movec', { ...frameOption(),
    via: {position: readVector('arc-via'), orientation: viaOrientation},
    pose: {position: readVector('arc-target'), orientation: targetOrientation},
    speed: Number($('arc-speed').value),
    angular_speed: Number($('arc-angular-speed').value) * RAD,
  }, '圆弧轨迹已提交');
};

document.querySelectorAll('[data-view]').forEach(button => {
  button.onclick = () => {
    viewer?.setView(button.dataset.view);
    document.querySelectorAll('[data-view]').forEach(item => item.classList.toggle('active', item === button));
  };
});
$('reset-view').onclick = () => document.querySelector('[data-view="iso"]').click();
$('toggle-trail').onclick = () => {
  const visible = $('toggle-trail').getAttribute('aria-pressed') !== 'true';
  $('toggle-trail').setAttribute('aria-pressed', String(visible));
  if (viewer) viewer.trail.visible = visible;
};

setInterval(() => {
  const elapsed = lastReceived ? (performance.now() - lastReceived) / 1000 : Infinity;
  const age = elapsed + (state?.feedback_age || 0);
  $('feedback-age').textContent = Number.isFinite(age) ? `反馈延迟 ${Math.round(age * 1000)} ms` : '等待反馈';
  if (elapsed > 2 && connected) {
    setConnected(false, '反馈已过期');
    $('viewer-state').textContent = 'STALE';
    $('robot-mode').textContent = '反馈已过期';
  }
  $('state-rate').textContent = sampleTimes.length > 1 && elapsed < 2 ? Math.round((sampleTimes.length - 1) * 1000 / (sampleTimes.at(-1) - sampleTimes[0])) : '—';
}, 250);

async function init() {
  try {
    info = await request('/api/info');
    if ($('notice').textContent.startsWith('无法读取机器人信息：')) showNotice();
    $('robot-name').textContent = info.name || 'Robot';
    $('robot-description').textContent = `${info.joint_names.length} 自由度 · ${info.control_rate_hz || '—'} Hz 控制`;
    $('backend').textContent = info.backend === 'hardware' ? '真机 HARDWARE' : ['sim', 'simulation'].includes(info.backend) ? '仿真 SIMULATION' : info.backend || 'ROBOT';
    $('backend').classList.toggle('hardware', info.backend === 'hardware');
    $('base-frame').textContent = info.base_frame || 'base_link';
    $('tcp-frame').textContent = info.tcp_frame || 'tcp';
    buildJointRows(info.joint_names, info.joint_limits || []);
    realtime.configure(info);
    if (state) { copyJoints(); copyTCP(); copyArc(); }
  } catch (error) {
    showNotice(`无法读取机器人信息：${error.message}`);
    setTimeout(init, 1000);
    return;
  }
  // The control UI and fresh feedback must be painted before WebGL startup.
  // Loading (or failing to load) Three.js must never gate the ROS connection.
  await firstState;
  await new Promise(resolve => requestAnimationFrame(() => setTimeout(resolve, 0)));
  try {
    const {RobotViewer} = await import('./viewer.js');
    viewer = new RobotViewer($('robot-canvas'), $('viewport'), showNotice);
    viewer.angleOffsets = info?.angle_offsets || [];
    await realtime.setViewer(viewer);
    if (state) viewer.update(state);
    await viewer.load(info?.model_url || '/robot/model.urdf');
    viewer.loadedRevision = info?.model_sha256 || '';
    $('viewer-loading').hidden = true;
  } catch (error) {
    $('viewer-loading').textContent = `三维模型不可用：${error.message}`;
  }
}

// Telemetry starts independently: a model resource failure must not block controls.
connect();
init();
