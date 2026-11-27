/** Workspace changes are local UI actions: preserve inputs and never send commands. */
export function setupNavigation() {
  const $ = id => document.getElementById(id);
  const pages = {
    control: ['运行控制', 'CONTROL', 'control'],
    frames: ['工具与坐标', 'FRAMES', 'frames'],
    parameters: ['控制参数', 'PARAMETERS', 'parameters'],
    calibration: ['标定工作台', 'CALIBRATION', 'calibration'],
    health: ['状态诊断', 'DIAGNOSTICS', 'diagnostics'],
  };
  const tabs = [...document.querySelectorAll('[data-tab]')];
  const panels = {jog:'panel-jog', joints:'joint-form', tcp:'tcp-form', arc:'arc-form', gripper:'panel-gripper'};
  const activateTab = button => {
    tabs.forEach(tab => {
      const active = tab === button;
      tab.classList.toggle('active', active);
      tab.setAttribute('aria-selected', String(active));
      tab.tabIndex = active ? 0 : -1;
      $(panels[tab.dataset.tab]).hidden = !active;
    });
    $('motion-coordinate').hidden = !['tcp', 'arc'].includes(button.dataset.tab);
  };
  tabs.forEach((button, index) => {
    button.onclick = () => activateTab(button);
    button.onkeydown = event => {
      let next;
      if (event.key === 'ArrowRight') next = (index + 1) % tabs.length;
      if (event.key === 'ArrowLeft') next = (index + tabs.length - 1) % tabs.length;
      if (event.key === 'Home') next = 0;
      if (event.key === 'End') next = tabs.length - 1;
      if (next === undefined) return;
      event.preventDefault(); activateTab(tabs[next]); tabs[next].focus();
    };
  });
  document.querySelectorAll('[data-jog-space]').forEach(button => {
    button.onclick = () => {
      const tcp = button.dataset.jogSpace === 'tcp';
      document.querySelectorAll('[data-jog-space]').forEach(item => item.setAttribute('aria-pressed', String(item === button)));
      $('joint-jog').hidden = tcp; $('tcp-jog').hidden = !tcp;
      document.querySelectorAll('[data-jog-option="tcp"]').forEach(item => item.hidden = !tcp);
    };
  });
  const links = [...document.querySelectorAll('[data-workspace]')];
  function navigate(key, focus = false) {
    const [title, context, id] = pages[key] || pages.control;
    document.querySelectorAll('.workspace-page').forEach(page => page.hidden = page.id !== id);
    links.forEach(link => {
      const active = link.dataset.workspace === key;
      link.classList.toggle('active', active);
      if (active) link.setAttribute('aria-current', 'page'); else link.removeAttribute('aria-current');
    });
    $('workspace-title').textContent = title;
    $('workspace-context').textContent = context;
    document.title = `${title} · Piper 控制台`;
    if (focus) { window.scrollTo(0, 0); $('workspace-content').focus({preventScroll:true}); }
  }
  const fromHash = (focus = false) => {
    const raw = location.hash.slice(1), aliases = {motion:'control', jog:'control', tools:'frames'};
    const key = aliases[raw] || raw;
    navigate(pages[key] ? key : 'control', focus);
    if (raw === 'jog') activateTab($('tab-jog'));
  };
  links.forEach(link => {
    link.title = link.textContent.trim(); link.setAttribute('aria-label', link.title);
    link.onclick = event => {
      event.preventDefault();
      history.pushState(null, '', link.href);
      navigate(link.dataset.workspace, true);
    };
  });
  document.querySelector('.brand').onclick = event => {
    event.preventDefault(); history.pushState(null, '', '#control'); navigate('control', true);
  };
  window.addEventListener('hashchange', () => fromHash(true));
  window.addEventListener('popstate', () => fromHash(true));
  activateTab($('tab-jog')); fromHash();
}
