/** Schema-driven parameter editing; saved workspaces are always explicit. */
export function setupSettings({request, feedback, state}) {
  const $=id=>document.getElementById(id);
  let snapshot=null, inputs=new Map(), previewFrames=null, busy=false;
  const run=async fn=>{busy=true;try{await fn();}catch(e){feedback(e.message,'error');}finally{busy=false;}};
  function profiles(names) {
    const select=$('saved-settings'), chosen=select.value;
    select.replaceChildren(...names.map(name=>new Option(name,name)));
    if(names.includes(chosen)) select.value=chosen;
  }
  function render(data, values=data.values) {
    snapshot=data;inputs=new Map();$('settings-fields').replaceChildren();profiles(data.profiles);
    const groups=new Map();
    for(const [key,f] of Object.entries(data.fields)) {
      if(!groups.has(f.group)) {
        const box=document.createElement('details');box.className='settings-group';box.open=f.group==='电机增益';
        const title=document.createElement('summary');title.textContent=f.group;box.append(title);
        $('settings-fields').append(box);groups.set(f.group,box);
      }
      const row=document.createElement('div');row.className='setting-row';
      const label=document.createElement('div');label.className='setting-label';
      const title=document.createElement('strong');title.textContent=f.label;
      const note=document.createElement('small');note.textContent=`${f.unit||'无量纲'}${f.size?' · 从左到右 J1–J6':''} · ${f.mode==='disabled'?'需失能后应用':'停止运动后应用'}`;
      if(data.applied?.[key]!==undefined)note.textContent+=` · 读取时实际应用值 ${data.applied[key]}`;
      label.append(title,note);row.append(label);
      const valuesBox=document.createElement('div');valuesBox.className='setting-inputs';
      const elements=[];
      for(let i=0;i<(f.size||1);i++) {
        const input=document.createElement('input'); input.dataset.parameter=key;
        input.setAttribute('aria-label',f.label+(f.size?` J${i+1}`:''));
        input.type=f.type==='boolean'?'checkbox':'number';input.step='any';input.min=f.min;input.max=f.element_max?.[i]??f.max;
        if(f.type==='boolean') input.checked=values[key];
        else input.value=(f.size?values[key]?.[i]:values[key])??'';
        if(f.nullable) input.placeholder='未启用'; else input.required=f.type!=='boolean';
        elements.push(input);valuesBox.append(input);
      }
      inputs.set(key,elements);row.append(valuesBox);groups.get(f.group).append(row);
    }
    $('settings-status').textContent=`版本 ${data.revision} · ${Object.keys(data.fields).length} 项参数 · 保存不会触发运动`;
  }
  async function read() {
    previewFrames=null;render(await request('/api/settings'));
  }
  $('settings-read').onclick=()=>run(read);
  $('settings-form').onsubmit=e=>{e.preventDefault();run(async()=>{
    if(!snapshot)return;
    const changes={};
    for(const [key,elements] of inputs) {
      const f=snapshot.fields[key];
      const values=elements.map(e=>f.type==='boolean'?e.checked:e.value===''&&f.nullable?null:Number(e.value));
      const value=f.size?values:values[0];
      if(JSON.stringify(value)!==JSON.stringify(snapshot.values[key]))changes[key]=value;
    }
    // Profile restore validates parameters and coordinates together on the server.
    const result=previewFrames
      ? await request('/api/settings/restore',{...previewFrames,revision:snapshot.revision})
      : await request('/api/settings',{changes,revision:snapshot.revision});
    previewFrames=null;render(result);feedback('参数已应用，关节保持目标不变','success');
  });};
  $('settings-save').onclick=()=>run(async()=>{
    const result=await request('/api/settings/save',{name:$('settings-name').value});
    profiles(result.profiles);$('saved-settings').value=result.saved;
    feedback('已保存当前生效参数和坐标设置','success');
  });
  $('settings-preview').onclick=()=>run(async()=>{
    const name=$('saved-settings').value;
    if(!name)throw new Error('请先保存一个配置');
    const [saved,current]=await Promise.all([request('/api/settings/profiles/'+encodeURIComponent(name)),request('/api/settings')]);
    render(current,saved.values);previewFrames={name,content_hash:saved.content_hash};
    $('settings-status').textContent=`待恢复 ${name}：包含参数、工具 TCP 和参考坐标。点击应用后生效。`;
    // Editing a loaded profile switches to parameter-only apply instead of silently discarding edits.
    for(const fields of inputs.values())for(const input of fields)input.oninput=()=>{
      previewFrames=null;$('settings-status').textContent='配置预览已编辑：本次仅应用参数；坐标请在坐标面板单独设置。';
    };
  });
  read().catch(e=>{$('settings-status').textContent=e.message;});
  return next=>{
    const moving=next.motion?.status==='running'||next.mode?.startsWith('servo_')||next.operation?.active;
    $('settings-apply').disabled=busy||!snapshot||!next.connected||moving;
  };
}
