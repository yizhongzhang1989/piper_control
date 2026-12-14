// The recorder subscribes to hardware history. It never acquires a motion lease.
const el = key => document.getElementById('precision-' + key);
const status = text => { el('status').textContent = text; };
const busy = async (button, operation) => {
  button.disabled = true;
  try { await operation(); }
  catch (error) { status(error.message); }
  finally { refresh(); }
};
const key = 'piper-precision-run';
let runId = sessionStorage.getItem(key);
let report;
function refresh() {
  el('gravity').disabled = false;
  el('start').disabled = Boolean(runId);
  el('finish').disabled = !runId;
  el('badge').textContent = runId ? '正在记录' : '只读记录';
  el('fit').disabled = !el('train').files.length || !el('validation').files.length;
}
async function post(name, data) {
  const response = await fetch('/api/precision/' + name, {
    method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(data)
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.detail || '标定请求失败');
  return result;
}
function download(filename, data) {
  const link = document.createElement('a');
  link.download = filename;
  link.href = URL.createObjectURL(new Blob([data], {type:'application/octet-stream'}));
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}
el('start').onclick = () => busy(el('start'), async () => {
  const meta = await post('start', {});
  runId = meta.run_id;
  sessionStorage.setItem(key, runId);
  status(meta.arm_id + ' · ' + meta.backend + ' · 记录已开始。执行经预检的轨迹后，回到这里结束记录。');
});
el('finish').onclick = () => busy(el('finish'), async () => {
  const data = await post('finish', {run_id:runId});
  download('piper-' + runId + '.json', JSON.stringify(data));
  runId = null;
  sessionStorage.removeItem(key);
  status(data.error || ('已记录 ' + data.rows.length + ' 个周期。请保留原始文件。'));
});
el('train').onchange = el('validation').onchange = () => {
  el('result').hidden = true;
  refresh();
};
el('fit').onclick = () => busy(el('fit'), async () => {
  el('result').hidden = true;
  status('正在检查两轮采样并拟合…');
  const read = async id => JSON.parse(await el(id).files[0].text());
  report = await post('fit', {train:await read('train'), validation:await read('validation')});
  const s = report.screening, enc = report.encoder;
  const rows = s.validation_before_rad.map((value, i) => {
    const row = document.createElement('tr');
    const [lead, friction, acceleration] = s.fixed.coefficients[i];
    for (const field of ['J' + (i+1), value*1000, s.fixed.validation_rms_rad[i]*1000,
        s.scheduled.validation_rms_rad[i]*1000, s.load_observable[i] ? s.load_span_nm[i] : '未辨识',
        lead*1000, friction*1000, acceleration*1e6]) {
      const cell = document.createElement('td');
      cell.textContent = typeof field === 'number' ? field.toFixed(3) : field;
      row.append(cell);
    }
    return row;
  });
  el('axes').replaceChildren(...rows);
  el('summary').textContent = 'J2 工作域 ' + enc.domain_rad.map(x => x.toFixed(3)).join(' – ') +
    ' rad · 映射验证 RMS ' + enc.validation_rms_mrad.toFixed(3) + ' mrad · 延迟 ' +
    report.delay_ms.toFixed(1) + ' ms · 样本 ' + s.samples.join(' / ');
  status(report.arm_id + ' · ' + report.backend + ' · 离线拟合完成，未应用或验收。');
  el('result').hidden = false;
});
el('profile').onclick = () => download('precision-candidate.yaml', report.profile);
el('report').onclick = () => download('precision-report.json', JSON.stringify(report, null, 2));
refresh();

el('gravity').onclick = () => busy(el('gravity'), async () => {
  const files = [...el('gravity-files').files];
  const runs = await Promise.all(files.map(async f => JSON.parse(await f.text())));
  const result = await post('gravity', {runs});
  el('gravity-summary').textContent = Object.entries(result.axes).map(([j, a]) =>
    'J' + j + ' · ' + a.samples + ' 样本 · RMS ' + a.rms_before_nm.toFixed(3) + ' → ' +
    a.rms_fit_nm.toFixed(3) + ' Nm · 静摩擦 ' + a.stiction_nm.toFixed(3) + ' Nm').join('\n');
  download('gravity-candidate.yaml', result.model);
  status(result.arm_id + ' · ' + result.backend + ' · 重力候选仅为拟合结果，请用独立姿态验证。');
});
