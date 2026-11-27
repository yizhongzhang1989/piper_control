/** Calibration and incremental jogging share the public robot API. */
export function setupOperations({request, feedback, state, fmt}) {
  const $=id=>document.getElementById(id), rad=Math.PI/180;
  let busy=false, loaded=false, limits=[],lastFiles='',resultId='';
  const run=async fn=>{busy=true;try{await fn();}catch(e){feedback(e.message,'error');}finally{busy=false;}};
  request('/api/info').then(info=>limits=info.joint_limits).catch(()=>{});
  const range=()=>{
    const i=Number($('calibration-joint').value)-1,q=state()?.positions?.[i];
    if(!Number.isFinite(q))return;
    const lo=limits[i]?.lower??-Math.PI,hi=limits[i]?.upper??Math.PI;
    $('calibration-min').value=fmt(Math.max(lo+.03,q-.1)/rad,3);
    $('calibration-max').value=fmt(Math.min(hi-.03,q+.1)/rad,3);
  };
  $('calibration-range').onclick=range;
  $('calibration-joint').onchange=range;
  $('calibration-kind').onchange=()=>{
    const zero=$('calibration-kind').value==='gripper_zero';
    $('calibration-arm-fields').hidden=zero;$('calibration-zero-fields').hidden=!zero;
    $('calibration-speeds-row').hidden=$('calibration-kind').value!=='friction';
  };
  $('calibration-form').onsubmit=e=>{e.preventDefault();run(async()=>{
    const kind=$('calibration-kind').value;
    const body=kind==='gripper_zero'?{kind,confirm_supported:$('calibration-supported').checked,
      confirm_closed_unloaded:$('calibration-closed').checked}:{kind,joint:Number($('calibration-joint').value),
      q_min:Number($('calibration-min').value)*rad,q_max:Number($('calibration-max').value)*rad,
      num_points:Number($('calibration-points').value),settle_time:Number($('calibration-settle').value),
      approach_speed:.05,speeds:$('calibration-speeds').value.split(',').map(Number)};
    await request('/api/calibration/start',body);feedback('标定任务已启动，普通运动指令暂时互斥','success');
  });};
  $('calibration-stop').onclick=()=>run(async()=>{
    await request('/api/calibration/stop',{});feedback('标定采样已停止，保持最后目标','success');
  });
  $('calibration-apply').onclick=()=>run(async()=>{
    await request(`/api/calibration/${state().operation.id}/apply`,{});
    feedback('标定结果已应用，原结果备份可下载','success');
  });
  function multiply(a,b) {
    const [x,y,z,w]=a,[u,v,t,s]=b;
    return [w*u+x*s+y*t-z*v,w*v-x*t+y*s+z*u,w*t+x*v-y*u+z*s,w*s-x*u-y*v-z*t];
  }
  function rotate(q,v) {return multiply(multiply(q,[...v,0]),[-q[0],-q[1],-q[2],q[3]]).slice(0,3);}
  for(const kind of ['joint','tcp'])for(let axis=0;axis<6;axis++) {
    const row=document.createElement('div');row.className='jog-row';
    const label=document.createElement('span');label.textContent=kind==='joint'?`J${axis+1}`:['X','Y','Z','Rx','Ry','Rz'][axis];row.append(label);
    for(const sign of [-1,1]) {
      const button=document.createElement('button');button.className='button subtle';button.type='button';
      button.textContent=sign<0?'−':'+';button.dataset.jog=kind;button.setAttribute('aria-label',`${label.textContent} ${sign<0?'减':'加'}`);
      button.onclick=()=>run(async()=>{
        const next=state();
        const angle=Number($('jog-angle').value),distance=Number($('jog-distance').value);
        if(!Number.isFinite(angle)||angle<.1||angle>10||!Number.isFinite(distance)||distance<.1||distance>20)
          throw new Error('点动步长范围：角度 0.1–10°，平移 0.1–20 mm');
        if(kind==='joint') {
          const q=[...(next.target_positions||next.positions)];q[axis]+=sign*Number($('jog-angle').value)*rad;
          await request('/api/movej',{positions:q,duration:Math.max(.5,Math.abs(Number($('jog-angle').value))*rad*1.875/.1)});
        } else {
          const frame=$('jog-frame').value;
          const pose=structuredClone(frame==='reference'?next.tcp_pose_reference:next.tcp_pose);
          if(axis<3) {
            let v=[0,0,0];v[axis]=sign*Number($('jog-distance').value)/1000;
            if(frame==='tool')v=rotate(pose.orientation,v);
            pose.position=pose.position.map((x,i)=>x+v[i]);
          } else {
            const theta=sign*Number($('jog-angle').value)*rad/2,q=[0,0,0,Math.cos(theta)];q[axis-3]=Math.sin(theta);
            pose.orientation=frame==='tool'?multiply(pose.orientation,q):multiply(q,pose.orientation);
          }
          await request('/api/movel',{pose,frame:frame==='tool'?'base':frame,speed:.02,angular_speed:.1});
        }
        feedback('点动指令已接收','success');
      });row.append(button);
    }
    $(`${kind}-jog`).append(row);
  }
  return next=>{
    if(!loaded&&next.positions?.length&&limits.length){range();loaded=true;}
    const active=next.operation?.active,moving=active||next.motion?.status==='running'||next.mode?.startsWith('servo_');
    const zero=$('calibration-kind').value==='gripper_zero';
    $('calibration-start').disabled=busy||!next.connected||moving||(zero?next.enabled:!next.enabled);
    $('calibration-stop').disabled=!active||next.operation.kind==='gripper_zero';
    $('calibration-apply').disabled=busy||active||next.enabled||next.operation?.status!=='succeeded'||!next.operation?.result||next.operation.kind==='gripper_zero'||next.operation.result.applied;
    document.querySelectorAll('[data-jog]').forEach(b=>b.disabled=busy||moving||!next.connected||!next.enabled);
    const op=next.operation;
    $('calibration-progress').value=op?.progress||0;
    $('calibration-status').textContent=op?`${op.kind} J${op.joint} · ${op.status} / ${op.phase} · ${(op.progress*100).toFixed(0)}% · ${op.samples} 个样本${op.error?' · '+op.error:''}`:'尚未启动标定';
    if(op?.active){$('motion-kind').textContent='标定 '+op.kind;$('motion-state').textContent=`${op.phase} · ${op.samples} 个样本`;$('robot-mode').textContent='标定中';}
    if(op&&JSON.stringify(op.result)!==resultId){resultId=JSON.stringify(op.result);$('calibration-result').textContent=op.result?JSON.stringify(op.result,null,2):'';}
    const files=op?op.id+op.files.join(','):'';
    if(files!==lastFiles){lastFiles=files;$('calibration-files').replaceChildren();
      for(const name of op?.files||[]){const a=document.createElement('a');a.href=`/api/calibration/${op.id}/files/${name}`;a.textContent=name;a.download=name;$('calibration-files').append(a);}}
  };
}
