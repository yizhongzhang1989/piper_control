/** Calibration and incremental jogging share the public robot API. */
export function setupOperations({request, feedback, state, fmt, rpy}) {
  const $=id=>document.getElementById(id), rad=Math.PI/180;
  let busy=false, loaded=false, limits=[],lastFiles='',resultId='';
  const run=async fn=>{busy=true;try{await fn();}catch(e){feedback(e.message,'error');}finally{busy=false;}};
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
      button.dataset.axis=axis;button.dataset.sign=sign;
      button.onclick=()=>run(async()=>{
        const next=state();
        const angle=Number($('jog-angle').value),distance=Number($('jog-distance').value);
        if(!Number.isFinite(angle)||angle<.1||angle>10||!Number.isFinite(distance)||distance<.1||distance>20)
          throw new Error('点动步长范围：角度 0.1–10°，平移 0.1–20 mm');
        if(kind==='joint') {
          const q=[...(next.target_positions||next.positions)],limit=limits[axis];
          if(!limit)throw new Error('正在读取关节限位，请稍后重试');
          const start=q[axis],requested=start+sign*angle*rad;
          if(start<limit.lower-1e-8||start>limit.upper+1e-8)
            throw new Error(`J${axis+1} 当前保持目标 ${fmt(start/rad,4)}° 超出范围 [${fmt(limit.lower/rad,2)}, ${fmt(limit.upper/rad,2)}]°`);
          q[axis]=Math.max(limit.lower,Math.min(limit.upper,requested));
          if(Math.abs(q[axis]-start)<1e-8)throw new Error(`J${axis+1} 已到${sign<0?'下':'上'}限，只能向反方向点动`);
          await request('/api/movej',{positions:q,duration:Math.max(.5,Math.abs(q[axis]-start)*1.875/.1)});
          feedback(`J${axis+1} 点动目标 ${fmt(q[axis]/rad,2)}°${q[axis]!==requested?' · 步长缩短至关节限位':''}`,'success');
          return;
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
    const reading=document.createElement('span');reading.className='jog-reading';reading.id=`jog-reading-${kind}-${axis}`;
    reading.textContent='—';reading.setAttribute('aria-label',`${label.textContent} 当前反馈`);
    row.insertBefore(reading,row.lastChild);
    $(`${kind}-jog`).append(row);
  }
  const kindLabels={gravity:'重力与静摩擦',friction:'运动摩擦',gripper_zero:'夹爪零位'};
  const statusLabels={running:'采样中',fitting:'拟合中',succeeded:'已完成',failed:'失败',canceled:'已停止',cancelled:'已停止'};
  const phaseLabels={preparing:'准备采样',approach:'前往采样点',settle:'等待停稳',measure:'记录样本',sweep:'速度扫描',return:'返回起点',fitting:'拟合参数',complete:'完成',zeroing:'写入零位'};
  return (next, info)=>{
    if(info?.joint_limits)limits=info.joint_limits;
    if(!loaded&&next.positions?.length&&limits.length){range();loaded=true;}
    const active=next.operation?.active,moving=next.physical_teach?.pending||active||next.freedrive?.active||next.motion?.status==='running'||next.mode?.startsWith('servo_');
    const zero=$('calibration-kind').value==='gripper_zero';
    const calibrationAvailable=info?.calibration_available!==false;
    $('calibration-start').disabled=!calibrationAvailable||busy||!next.connected||moving||(zero?next.enabled:!next.enabled);
    $('calibration-stop').disabled=!active||next.operation.kind==='gripper_zero';
    $('calibration-apply').disabled=busy||active||next.enabled||next.operation?.status!=='succeeded'||!next.operation?.result||next.operation.kind==='gripper_zero'||next.operation.result.applied;
    document.querySelectorAll('[data-jog]').forEach(b=>{
      const axis=Number(b.dataset.axis),sign=Number(b.dataset.sign),limit=limits[axis];
      const q=(next.target_positions||next.positions)?.[axis];
      const atLimit=b.dataset.jog==='joint'&&limit&&Number.isFinite(q)
        &&(sign<0?q<=limit.lower+1e-8:q>=limit.upper-1e-8);
      b.disabled=busy||moving||!next.connected||!next.enabled||Boolean(next.errors?.length)
        ||(b.dataset.jog==='joint'&&!limit)||atLimit;
      b.title=atLimit?`J${axis+1} 已到${sign<0?'下':'上'}限，只能向反方向点动`:'';
    });
    const op=next.operation;
    $('calibration-progress').value=op?.progress||0;
    $('calibration-empty').hidden=Boolean(op);
    $('calibration-badge').textContent=op?(statusLabels[op.status]||op.status):'未开始';
    $('calibration-step-run').classList.toggle('active',Boolean(op?.active));
    $('calibration-step-result').classList.toggle('active',op?.status==='succeeded');
    $('calibration-status').textContent=op?`${kindLabels[op.kind]||op.kind}${op.kind==='gripper_zero'?'':` · J${op.joint}`} · ${phaseLabels[op.phase]||op.phase} · ${((op.progress||0)*100).toFixed(0)}% · ${op.samples||0} 个样本${op.error?' · '+op.error:''}`:'尚未启动标定';
    $('calibration-readiness').textContent=!calibrationAvailable?'当前控制器不支持在线标定':!next.connected?'等待机器人连接':moving?'当前任务结束后可启动新的标定':zero?(next.enabled?'夹爪零位标定需先可靠支撑机械臂并失能':'检查支撑与空载闭合条件后启动'):(next.enabled?'已就绪 · 确认采样范围后可开始':'使能机械臂后可开始采样');
    (next.positions||[]).forEach((q,i)=>{$(`jog-reading-joint-${i}`).textContent=fmt(q/rad,2)+'°';});
    const jogSpace=document.querySelector('[data-jog-space][aria-pressed=true]').dataset.jogSpace;
    const jogFrame=$('jog-frame').value;
    document.querySelector('.jog-panel .panel-note').textContent=jogSpace==='joint'?'显示实测关节角度。每次点击移动一个步长。':jogFrame==='tool'?'沿工具轴点动；数值显示基座下的 TCP 位姿。':`显示${jogFrame==='reference'?'参考':'基座'}坐标下的 TCP 位姿。每次点击移动一个步长。`;
    const pose=jogFrame==='reference'?next.tcp_pose_reference:next.tcp_pose;
    const values=pose?[...pose.position.map(v=>v*1000),...rpy(pose.orientation).map(v=>v/rad)]:[];
    values.forEach((v,i)=>{$(`jog-reading-tcp-${i}`).textContent=fmt(v,i<3?1:2)+(i<3?' mm':'°');});
    if(op?.active){$('motion-kind').textContent='标定 '+(kindLabels[op.kind]||op.kind);$('motion-state').textContent=`${phaseLabels[op.phase]||op.phase} · ${op.samples} 个样本`;$('robot-mode').textContent='标定中';}
    if(JSON.stringify(op?.result||null)!==resultId){resultId=JSON.stringify(op?.result||null);$('calibration-result').textContent=op?.result?JSON.stringify(op.result,null,2):'';
      $('calibration-metrics').replaceChildren();
      const labels={rmse_cad:'原模型 RMSE',rmse_calibrated:'标定后 RMSE',static_friction:'静摩擦',rmse_total:'总拟合 RMSE',rmse_stribeck:'摩擦 RMSE',rmse_cogging:'齿槽拟合 RMSE',rmse_modulation:'调制拟合 RMSE'};
      for(const [key,value] of Object.entries(op?.result?.metrics||{}))if(Number.isFinite(value)){
        const card=document.createElement('div');card.textContent=labels[key]||key;
        const number=document.createElement('strong');number.textContent=fmt(value,4);card.append(number);$('calibration-metrics').append(card);
      }
    }
    const files=op?op.id+op.files.join(','):'';
    if(files!==lastFiles){lastFiles=files;$('calibration-files').replaceChildren();
      for(const name of op?.files||[]){const a=document.createElement('a');a.href=`/api/calibration/${op.id}/files/${name}`;a.textContent=name;a.download=name;$('calibration-files').append(a);}}
  };
}
