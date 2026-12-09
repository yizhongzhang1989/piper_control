import {setupSettings} from './settings.js';
import {setupOperations} from './operations.js';
/** Additional robot tools use the same public API as external controllers. */
export function setupWorkbench({request, feedback, state, fields, vector, quaternion, rpy, fmt}) {
  const $ = id => document.getElementById(id), rad = Math.PI / 180;
  const updateSettings = setupSettings({request, feedback, state});
  const updateOperations = setupOperations({request,feedback,state,fmt,rpy});
  for (const kind of ['tool', 'reference']) {
    fields(`${kind}-position`, `${kind}-p`, ['X', 'Y', 'Z'], 'any');
    fields(`${kind}-rotation`, `${kind}-r`, ['Roll', 'Pitch', 'Yaw'], 'any');
  }
  const fill = (kind, pose) => {
    pose.position.forEach((v,i) => { $(`${kind}-p-${i}`).value = fmt(v,6); });
    rpy(pose.orientation).forEach((v,i) => { $(`${kind}-r-${i}`).value = fmt(v/rad,4); });
  };
  let loaded = false, jsonStamp = 0;
  const run = async fn => { try { await fn(); } catch(e) { feedback(e.message, 'error'); } };
  $('read-frames').onclick = () => run(async () => {
    const data = await request('/api/frames');
    fill('tool', data.tool); fill('reference', data.reference);
    feedback('已读取当前工具和参考坐标设置', 'success');
  });
  $('reference-current').onclick = () => {
    if (state()?.tcp_pose) fill('reference', state().tcp_pose);
    feedback('已填入当前 TCP 位姿；应用后作为参考坐标原点');
  };
  $('reference-base').onclick = () => fill('reference', {position:[0,0,0],orientation:[0,0,0,1]});
  $('frames-form').onsubmit = event => {
    event.preventDefault(); run(async () => {
      const body = Object.fromEntries(['tool','reference'].map(k => [k, {
        position:vector(`${k}-p`),orientation:quaternion(vector(`${k}-r`).map(v => v*rad))}]));
      await request('/api/frames',body); feedback('坐标设置已应用，关节保持目标未改变', 'success');
    });
  };
  const grip = width => run(async () => {
    await request('/api/gripper', {width,effort:Number($('gripper-effort').value)});
    feedback('夹爪指令已接收，请观察实际宽度反馈', 'success');
  });
  $('gripper-form').onsubmit = event => { event.preventDefault(); grip(Number($('gripper-width').value)/1000); };
  $('gripper-open').onclick = () => grip(.07);
  $('gripper-close').onclick = () => grip(0);
  $('gripper-copy').onclick = () => { if(Number.isFinite(state()?.gripper?.width)) $('gripper-width').value = fmt(state().gripper.width*1000,1); };
  return (next, info) => {
    updateSettings(next);
    updateOperations(next, info);
    const frames = next.frames, gripper=next.gripper;
    $('motion-frame').querySelector('[value=reference]').disabled = !frames;
    if (!frames) $('motion-frame').value = 'base';
    if (frames && !loaded) { fill('tool',frames.tool); fill('reference',frames.reference); loaded=true; }
    const busy = next.physical_teach?.pending || next.freedrive?.active || next.motion?.status === 'running' || next.mode?.startsWith('servo_') || next.operation?.active;
    $('apply-frames').disabled = !frames || !next.connected || busy;
    $('read-frames').disabled = !frames;
    $('frame-status').textContent = frames ? `当前生效 · 版本 ${frames.revision} · ${busy?'运动中不可修改':'可修改'}` : '等待支持坐标设置的服务';
    $('gripper-actual').textContent = Number.isFinite(gripper?.width) ? `${fmt(gripper.width*1000,2)} mm` : '—';
    $('gripper-state').textContent = !gripper?.available ? '无夹爪反馈' : !gripper.connected ? '反馈过期' : gripper.enabled ? '已使能' : '未使能';
    for (const id of ['gripper-send','gripper-open','gripper-close']) $(id).disabled = next.physical_teach?.pending || next.freedrive?.active || !next.connected || !next.enabled || !gripper?.connected || !gripper?.available || next.operation?.active;
    $('gripper-force').textContent = `反馈力度 ${fmt(gripper?.effort)} · 速度 ${fmt(Number.isFinite(gripper?.velocity)?gripper.velocity*1000:null)} mm/s`;
    const d=next.extra?.driver, sim=next.simulation;
    $('loop-rate').textContent = `${fmt(next.control_rate_hz,1)} Hz`;
    $('can-rate').textContent = d ? `${fmt(d.rates?.can_rx_hz,1)} Hz` : next.backend === 'hardware' ? '未提供' : '仿真';
    $('gravity-status').textContent = fmt(d?.gravity_scale_applied ?? sim?.gravity_scale);
    $('friction-status').textContent = fmt(d?.friction_scale_applied ?? sim?.friction_scale);
    $('feedforward-status').textContent = fmt(next.extra?.tracking_feedforward?.friction_scale ?? sim?.reference_friction_scale);
    $('driver-ready').textContent = next.command_ready === undefined ? (next.connected?'就绪':'离线') : next.command_ready?'已确认':'未确认';
    const gains = next.extra?.command_gains;
    const values = [gains?.kp ?? sim?.command_kp, gains?.kd ?? sim?.command_kd,
      d?.applied_kp ?? sim?.effective_kp, d?.applied_kd ?? sim?.effective_kd];
    for (let i=0;i<6;i++) for (let j=0;j<4;j++) $(`gain-${i}-${j}`).textContent = fmt(values[j]?.[i],3);
    if ($('diagnostic-json').parentElement.open && performance.now()-jsonStamp > 500) {
      $('diagnostic-json').textContent = JSON.stringify(next.extra || next.simulation || {
        ros2_control:next.ros2_control,position_source:next.position_source,
        firmware_joint_positions:next.firmware_joint_positions},null,2);
      jsonStamp = performance.now();
    }
  };
}
