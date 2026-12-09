/** Schema-driven editing with explicit draft, apply, and saved-profile states. */
export function setupSettings({request, feedback, state}) {
  const $ = id => document.getElementById(id);
  let snapshot = null, inputs = new Map(), previewFrames = null, busy = false;
  let activeCategory = '电机增益';
  const groups = new Map();
  const run = async fn => {
    busy = true; refresh();
    try { await fn(); } catch (e) { feedback(e.message, 'error'); }
    finally { busy = false; refresh(); }
  };
  function profiles(names) {
    const select = $('saved-settings'), chosen = select.value;
    select.replaceChildren(...names.map(name => new Option(name, name)));
    if (names.includes(chosen)) select.value = chosen;
  }
  function valueFor(key, elements) {
    const f = snapshot.fields[key];
    const values = elements.map(input => f.type === 'boolean' ? input.checked : input.value === '' && f.nullable ? null : Number(input.value));
    return f.size ? values : values[0];
  }
  function changes() {
    const result = {};
    for (const [key, elements] of inputs) {
      const value = valueFor(key, elements);
      if (JSON.stringify(value) !== JSON.stringify(snapshot.values[key])) result[key] = value;
    }
    return result;
  }
  function selectCategory(name) {
    activeCategory = name;
    for (const [group, {button, box}] of groups) {
      button.classList.toggle('active', group === name);
      button.setAttribute('aria-pressed', String(group === name));
      box.hidden = group !== name;
    }
  }
  function refresh() {
    const draft = snapshot ? changes() : {}, count = Object.keys(draft).length;
    for (const [key, elements] of inputs) elements[0].closest('.setting-row').classList.toggle('changed', key in draft);
    $('settings-dirty').textContent = previewFrames ? `待恢复配置 · ${count} 项参数差异 + 坐标` : count ? `${count} 项改动尚未应用` : '与生效值一致';
    $('settings-dirty').classList.toggle('changed', count > 0 || Boolean(previewFrames));
    $('settings-apply').textContent = previewFrames ? '应用并恢复配置' : '应用参数';
    const next = state(), moving = next?.physical_teach?.pending || next?.freedrive?.active || next?.motion?.status === 'running' || next?.mode?.startsWith('servo_') || next?.operation?.active;
    const live = count > 0 && !previewFrames && Object.keys(draft).every(key => snapshot.fields[key].mode === 'live');
    $('settings-apply').disabled = busy || !snapshot || !next?.connected || next?.physical_teach?.pending || next?.errors?.length > 0 || (moving && !live) || (!count && !previewFrames);
    $('settings-read').disabled = busy;
    $('settings-save').disabled = busy || !snapshot;
    $('settings-preview').disabled = busy || !$('saved-settings').value;
  }
  function render(data, values = data.values) {
    snapshot = data; inputs = new Map(); groups.clear();
    $('settings-fields').replaceChildren(); $('settings-categories').replaceChildren(); profiles(data.profiles);
    for (const [key, f] of Object.entries(data.fields)) {
      if (!groups.has(f.group)) {
        const box = document.createElement('section'); box.className = 'settings-group';
        const title = document.createElement('h3'); title.textContent = f.group; box.append(title);
        const button = document.createElement('button'); button.type = 'button';
        const name = document.createElement('span'); name.textContent = f.group;
        const count = document.createElement('small');
        button.append(name, count); button.onclick = () => selectCategory(f.group);
        $('settings-fields').append(box); $('settings-categories').append(button);
        groups.set(f.group, {box, button, count, size:0});
      }
      const group = groups.get(f.group); group.count.textContent = ++group.size;
      const row = document.createElement('div'); row.className = 'setting-row';
      const label = document.createElement('div'); label.className = 'setting-label';
      const title = document.createElement('strong'); title.textContent = f.label;
      const note = document.createElement('small');
      note.textContent = `${f.unit || '无量纲'} · ${f.mode === 'live' ? '可在运动中应用' : f.mode === 'disabled' ? '需失能后应用' : '停止运动后应用'}`;
      if (key === 'motion.joint_velocity') note.textContent += ' · 留空不限制该关节的目标速度';
      if (data.applied?.[key] !== undefined) note.textContent += ` · 读取时实际应用值 ${data.applied[key]}`;
      label.append(title, note); row.append(label);
      const valuesBox = document.createElement('div'); valuesBox.className = 'setting-inputs';
      const elements = [];
      for (let i = 0; i < (f.size || 1); i++) {
        const wrapper = document.createElement('label');
        if (f.size) wrapper.textContent = `J${i + 1}`;
        const input = document.createElement('input'); input.dataset.parameter = key;
        input.setAttribute('aria-label', f.label + (f.size ? ` J${i + 1}` : ''));
        input.type = f.type === 'boolean' ? 'checkbox' : 'number'; input.step = 'any';
        if (f.min !== undefined) input.min = f.min;
        if ((f.element_max?.[i] ?? f.max) !== undefined) input.max = f.element_max?.[i] ?? f.max;
        if (f.type === 'boolean') input.checked = values[key];
        else input.value = (f.size ? values[key]?.[i] : values[key]) ?? '';
        if (f.nullable) input.placeholder = '未启用'; else input.required = f.type !== 'boolean';
        elements.push(input); wrapper.append(input);
        if (f.type === 'boolean') wrapper.append(document.createTextNode('启用'));
        valuesBox.append(wrapper);
      }
      inputs.set(key, elements); row.append(valuesBox); group.box.append(row);
    }
    selectCategory(groups.has(activeCategory) ? activeCategory : groups.keys().next().value);
    $('settings-status').textContent = `版本 ${data.revision} · ${Object.keys(data.fields).length} 项参数`;
    refresh();
  }
  async function read() { previewFrames = null; render(await request('/api/settings')); }
  $('settings-read').onclick = () => run(read);
  // Reveal an invalid input's category before native validation focuses it.
  $('settings-form').noValidate = true;
  $('settings-form').onsubmit = event => {
    event.preventDefault();
    for (const [key, elements] of inputs) for (const input of elements) {
      if (!input.checkValidity()) {
        selectCategory(snapshot.fields[key].group); input.reportValidity(); return;
      }
    }
    run(async () => {
      if (!snapshot) return;
      const result = previewFrames
        ? await request('/api/settings/restore', {...previewFrames, revision:snapshot.revision})
        : await request('/api/settings', {changes:changes(), revision:snapshot.revision});
      previewFrames = null; render(result); feedback('参数已应用，关节保持目标不变', 'success');
    });
  };
  $('settings-save').onclick = () => {
    if (!$('settings-name').reportValidity()) return;
    run(async () => {
      const result = await request('/api/settings/save', {name:$('settings-name').value});
      profiles(result.profiles); $('saved-settings').value = result.saved;
      feedback('已保存当前生效参数和坐标设置', 'success');
    });
  };
  $('settings-preview').onclick = () => run(async () => {
    const name = $('saved-settings').value;
    if (!name) throw new Error('请先保存一个配置');
    const [saved, current] = await Promise.all([
      request('/api/settings/profiles/' + encodeURIComponent(name)), request('/api/settings'),
    ]);
    render(current, saved.values); previewFrames = {name, content_hash:saved.content_hash};
    $('settings-status').textContent = `预览 ${name} · 应用后恢复参数与坐标`;
    refresh();
  });
  $('settings-fields').addEventListener('input', () => {
    if (previewFrames) {
      previewFrames = null;
      $('settings-status').textContent = '已编辑预览：仅应用参数；坐标可在工具与坐标中设置。';
    }
    refresh();
  });
  read().catch(e => { $('settings-status').textContent = e.message; });
  return refresh;
}
