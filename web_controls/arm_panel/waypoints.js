/* A draft editor and read-only RUA preview. No enable, lease or motion calls. */
(() => {
  const el = id => document.getElementById(id);
  const storageKey = 'rua-waypoint-draft-v1';
  let points = [], robot = null, cursor = null, selected = -1, checked = null, busy = false, epoch = 0, checkedContext = null;
  let message = 'Draft · no waypoint checks yet.';
  const clone = value => JSON.parse(JSON.stringify(value));
  const poseText = p => p.map((x, i) => `${['X', 'Y', 'Z'][i]} ${x.toFixed(1)}`).join(' · ') + ' mm';
  const finiteVector = (a, n) => Array.isArray(a) && a.length === n && a.every(x => typeof x === 'number' && Number.isFinite(x));
  function validPoint(p) {
    return p && finiteVector(p.position_mm, 3) && p.position_mm.every(x => Math.abs(x) <= 2000)
      && finiteVector(p.quaternion, 4) && Math.abs(Math.hypot(...p.quaternion) - 1) <= .001;
  }
  function live() { return fresh() && !arm.fault && !arm.active_trip && !arm.interlocks.length && ['holding', 'disabled'].includes(arm.mode); }
  function cached() { return arm?.tool && finiteVector(arm.tool.position, 3) && finiteVector(arm.tool.quaternion, 4); }
  function save() {
    try { localStorage.setItem(storageKey, JSON.stringify(documentValue())); }
    catch { message = 'Browser storage unavailable. Export JSON to keep this draft.'; }
  }
  function documentValue() {
    return {schema_version: 1, kind: 'rua_waypoint_draft', name: el('path-name').value,
      robot, waypoints: points, preview_speed_degrees_per_second: Number(el('path-speed').value),
      validation: 'Draft only; recheck against current robot feedback. No execution authority.',
      gripper_policy: 'Opening recorded as context only; this path contains no gripper commands.'};
  }
  function changed(text = 'Draft changed · check again with RUA.') {
    epoch++; checked = null; checkedContext = null; message = text; save(); render();
  }
  function setCursor(p) { cursor = {position_mm: [...p.position_mm], quaternion: [...p.quaternion]}; }
  function add(p) {
    if (points.length >= 24) throw new Error('The path is limited to 24 waypoints.');
    points.push({...clone(p), id: newClientId()}); selected = points.length - 1; setCursor(p); changed();
  }
  function importValue(value) {
    if (!value || value.schema_version !== 1 || value.kind !== 'rua_waypoint_draft'
        || !Array.isArray(value.waypoints) || value.waypoints.length > 24
        || !value.waypoints.every(validPoint)
        || !(value.robot == null || typeof value.robot === 'string')) throw new Error('Invalid RUA waypoint draft.');
    // Copy only known data fields. Imported labels and metadata never become HTML.
    points = value.waypoints.map(p => ({id: newClientId(), position_mm: [...p.position_mm],
      quaternion: [...p.quaternion], source: ['measured', 'reference', 'draft'].includes(p.source) ? p.source : 'draft',
      sampled_unix_nano: typeof p.sampled_unix_nano === 'string' ? p.sampled_unix_nano.slice(0,30) : null,
      joints_rad: finiteVector(p.joints_rad,5) ? [...p.joints_rad] : null,
      gripper_opening: typeof p.gripper_opening === 'number' && Number.isFinite(p.gripper_opening) ? p.gripper_opening : null}));
    robot = value.robot; selected = points.length - 1; cursor = null;
    if (selected >= 0) setCursor(points[selected]);
    el('path-name').value = typeof value.name === 'string' ? value.name.slice(0,80) : 'Imported trajectory';
    const speed = value.preview_speed_degrees_per_second;
    el('path-speed').value = [1,3,5].includes(speed) ? String(speed) : '3';
    changed('Loaded draft · prior checks are invalid. Check with current RUA feedback.');
  }
  function renderButtons() {
    if (checked && checkedContext && (!live() || robot !== data?.station?.robot || arm.revision !== checkedContext.revision
        || arm.last_command?.command_id !== checkedContext.command
        || arm.measured_joints.some((v,i) => Math.abs(v-checkedContext.joints[i])>.015))) {
      checked=null;checkedContext=null;message='Robot feedback changed or became unavailable · check this draft again.';render();return;
    }
    const free = !busy && !pending && !data?.busy && !geminiBusy;
    el('capture-waypoint').disabled = !free || !live() || points.length >= 24;
    el('reference-waypoint').disabled = !free || !cached() || points.length > 0;
    el('reference-waypoint').hidden = live();
    document.querySelectorAll('[data-pad-axis]').forEach(b => b.disabled = busy || !cursor);
    el('add-waypoint').disabled = busy || !cursor || points.length >= 24;
    el('update-waypoint').disabled = busy || !cursor || selected < 0;
    el('clear-waypoints').disabled = busy || !points.length;
    el('export-waypoints').disabled = busy || !points.length;
    el('import-waypoints').disabled = busy;
    el('preview-waypoints').disabled = !free || !live() || points.length < 2;
    ['path-name', 'path-speed', 'pad-step'].forEach(id => el(id).disabled = busy);
    el('waypoint-feedback').textContent = live() ? 'Live pose capture available · no motor control needed.'
      : cached() ? 'Arm unavailable · last-known pose is an offline reference, not a fresh measurement.'
      : 'No arm pose available · import a saved draft to plan offline.';
  }
  function render() {
    renderButtons(); el('draft-pose').textContent = cursor ? poseText(cursor.position_mm) : 'Capture or load a starting pose';
    el('path-status').textContent = message; el('waypoint-count').textContent = `${points.length} / 24`;
    const list = el('waypoint-list'); list.replaceChildren();
    if (!points.length) { const li = document.createElement('li'); li.className = 'empty-path'; li.textContent = 'Capture a live pose, use a last-known reference, or import a saved path.'; list.append(li); }
    points.forEach((p, i) => {
      const li = document.createElement('li'); li.className = 'waypoint' + (selected === i ? ' selected' : '');
      const choose = document.createElement('button'); choose.className = 'waypoint-select'; choose.disabled = busy;
      const title = document.createElement('strong'); title.textContent = `W${i+1} · ${p.source === 'measured' ? 'Captured pose' : p.source === 'reference' ? 'Last-known reference' : 'Draft target'}`;
      const detail = document.createElement('small'); detail.textContent = poseText(p.position_mm);
      choose.append(title, detail); choose.addEventListener('click', () => { selected = i; setCursor(p); render(); });
      li.append(choose);
      for (const [label, action, disabled] of [
        ['↑', () => movePoint(i, -1), i === 0], ['↓', () => movePoint(i, 1), i === points.length - 1],
        ['×', () => { points.splice(i, 1); selected = Math.min(i, points.length - 1); cursor = null; if (selected >= 0) setCursor(points[selected]); changed(); }, false]]) {
        const b = document.createElement('button'); b.textContent = label; b.disabled = busy || disabled;
        b.setAttribute('aria-label', `${label === '×' ? 'Remove' : label === '↑' ? 'Move earlier' : 'Move later'} waypoint ${i+1}`);
        b.addEventListener('click', action); li.append(b);
      }
      list.append(li);
    });
    el('route-scrub').disabled = points.length < 2;
    el('joint-preview').hidden = !checked;
    if (checked) el('path-joints').textContent = checked.waypoints.map((p,i) => `W${i+1}: ` + p.joints_rad.map(x => (x*180/Math.PI).toFixed(2)+'°').join(' · ')).join('\n') + '\n\n' + checked.validation_scope;
    draw();
  }
  function movePoint(i, delta) {
    [points[i], points[i+delta]] = [points[i+delta], points[i]]; selected = i+delta; setCursor(points[selected]); changed();
  }
  function moveDraft(delta) {
    if (busy || !cursor) throw new Error('Capture a live pose or load a reference before moving the draft.');
    if (!finiteVector(delta,3) || Math.hypot(...delta)>10.001) throw new Error('Draft increments must be at most 10 mm.');
    const target=cursor.position_mm.map((v,i)=>v+delta[i]);
    if (target.some(v=>Math.abs(v)>2000)) throw new Error('Draft coordinates are limited to ±2000 mm.');
    cursor.position_mm=target;
    el('draft-pose').textContent=poseText(target);draw();
    return poseText(target);
  }
  window.ruaWaypoints={moveDraft, command(kind) {
    if(kind==='add_waypoint') {if(!cursor||busy)throw new Error('Load a starting pose first.');add({...cursor,source:'draft'});return;}
    const id={capture_waypoint:'capture-waypoint',preview_path:'preview-waypoints'}[kind];
    if(!id||el(id).disabled)throw new Error('This operation is unavailable. Check live feedback and the waypoint list.');
    el(id).click();
  }};
  function route() {
    if (!checked) return points.map(p => p.position_mm);
    const positions = checked.waypoints.map(p => p.position_mm);
    if (Math.hypot(...positions[0].map((x,i) => x-checked.start.position_mm[i])) > .1) positions.unshift(checked.start.position_mm);
    return positions;
  }
  function draw() {
    const path = route(), ratio = Number(el('route-scrub').value)/1000;
    const lengths = path.slice(1).map((p,i) => Math.hypot(...p.map((v,j) => v-path[i][j])));
    const total = lengths.reduce((a,b) => a+b,0); let remaining = total*ratio, mark = path[0];
    for (let i=0; i<lengths.length; i++) {
      if (remaining <= lengths[i]) { const f = lengths[i] ? remaining/lengths[i] : 0; mark = path[i].map((v,j) => v+(path[i+1][j]-v)*f); break; }
      remaining -= lengths[i]; mark = path[i+1];
    }
    el('route-progress').textContent = mark ? `${Math.round(ratio*100)}% · ${poseText(mark)}` : '—';
    for (const [id, axis] of [['path-xy',1], ['path-xz',2]]) {
      const c = el(id), ctx = c.getContext('2d'), w = c.width, h = c.height;
      ctx.clearRect(0,0,w,h); ctx.fillStyle = '#0b1420'; ctx.fillRect(0,0,w,h);
      if (!path.length) { ctx.fillStyle = '#8ea3bd'; ctx.font = '16px system-ui'; ctx.textAlign = 'center'; ctx.fillText('Your waypoint route appears here',w/2,h/2); continue; }
      const all = [...path, ...(cursor ? [cursor.position_mm] : [])];
      const xs = all.map(p => p[0]), ys = all.map(p => p[axis]);
      const cx = (Math.min(...xs)+Math.max(...xs))/2, cy = (Math.min(...ys)+Math.max(...ys))/2;
      const scale = Math.min((w-95)/Math.max(30,Math.max(...xs)-Math.min(...xs)), (h-75)/Math.max(30,Math.max(...ys)-Math.min(...ys)));
      const xy = p => [w/2+(p[0]-cx)*scale, h/2-(p[axis]-cy)*scale];
      ctx.strokeStyle = '#223348'; ctx.lineWidth = 1;
      for (let i=1;i<5;i++) {ctx.beginPath();ctx.moveTo(i*w/5,20);ctx.lineTo(i*w/5,h-25);ctx.stroke();ctx.beginPath();ctx.moveTo(25,i*h/5);ctx.lineTo(w-20,i*h/5);ctx.stroke();}
      ctx.fillStyle = '#90a3bd'; ctx.font = '13px system-ui'; ctx.textAlign = 'left';
      ctx.fillText(`+${axis===1?'Y':'Z'} ↑`,12,18);ctx.fillText('+X →',w-60,h-8);
      ctx.fillText(`X ${Math.min(...xs).toFixed(0)}…${Math.max(...xs).toFixed(0)} mm`,12,h-8);
      ctx.strokeStyle = checked ? '#83dfbc' : '#78a9e7'; ctx.lineWidth = 3; ctx.setLineDash(checked ? [] : [7,5]); ctx.beginPath();
      path.forEach((p,i) => {const [x,y]=xy(p); if(i) ctx.lineTo(x,y); else ctx.moveTo(x,y);});ctx.stroke();ctx.setLineDash([]);
      path.forEach((p,i) => {const [x,y]=xy(p);ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);ctx.fillStyle='#83dfbc';ctx.fill();ctx.fillStyle='#e9edf5';ctx.fillText(checked && path.length>points.length ? (i ? `W${i}` : 'Now') : `W${i+1}`,x+9,y-9);});
      if (cursor) {const [x,y]=xy(cursor.position_mm);ctx.strokeStyle='#ffc889';ctx.lineWidth=2;ctx.beginPath();ctx.arc(x,y,10,0,Math.PI*2);ctx.stroke();}
      if (mark) {const [x,y]=xy(mark);ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.fill();}
    }
  }
  async function readOnlyAction(action, extra = {}) {
    if (busy || pending) return;
    busy = true; pending = true; render(); window.renderButtons();
    try {
      const result = await api({action, revision: arm?.revision, robot, ...extra});
      return result;
    } finally {busy=false;pending=false;render();window.renderButtons();}
  }
  el('capture-waypoint').addEventListener('click', async () => {
    try {const p = await readOnlyAction('waypoint_capture'); if (!p) return; if (robot && robot !== p.robot) throw new Error('Clear this draft before switching robots.'); robot = p.robot; add(p); message='Measured pose captured. Use the pad to draft the next waypoint.'; render();}
    catch (e) {message=e.message; render();}
  });
  el('reference-waypoint').addEventListener('click', () => {
    if (!cached() || points.length) return; robot=data.station.robot;
    add({position_mm:arm.tool.position.map(x=>x*1000),quaternion:[...arm.tool.quaternion],source:'reference',sampled_unix_nano:arm.sampled_unix_nano,gripper_opening:arm.gripper_opening});
    message='Offline reference loaded. This pose and scene have not been freshly verified.';render();
  });
  document.querySelectorAll('[data-pad-axis]').forEach(b => b.addEventListener('click', () => {
    if (!cursor || busy) return; const axis=Number(b.dataset.padAxis), value=cursor.position_mm[axis]+Number(b.dataset.padSign)*Number(el('pad-step').value);
    if (Math.abs(value)>2000) {message='Draft coordinates are limited to ±2000 mm.';render();return;}
    cursor.position_mm[axis]=Math.round(value*10000)/10000;render();
  }));
  el('add-waypoint').addEventListener('click', () => {try {if(cursor)add({...cursor,source:'draft'});}catch(e){message=e.message;render();}});
  el('update-waypoint').addEventListener('click', () => {if(cursor&&selected>=0){points[selected]={...clone(cursor),id:points[selected].id,source:'draft'};changed();}});
  el('clear-waypoints').addEventListener('click', () => {points=[];cursor=null;selected=-1;robot=null;changed('Empty draft. Capture a pose to begin.');});
  el('path-name').addEventListener('input',save);
  el('path-speed').addEventListener('change',()=>changed());
  el('route-scrub').addEventListener('input',draw);
  el('preview-waypoints').addEventListener('click', async () => {
    const requestedEpoch=epoch;
    message='Checking waypoint IK and compiling the route with RUA…';render();
    try {const result=await readOnlyAction('waypoint_preview',{waypoints:points.map(p=>({position_mm:p.position_mm,quaternion:p.quaternion})),speed:Number(el('path-speed').value)});
      if(!result)return;if(epoch!==requestedEpoch){message='Draft changed during checking. Check again.';render();return;}
      checked=result;checkedContext={revision:arm.revision,command:arm.last_command?.command_id,joints:[...arm.measured_joints]};message='Waypoint IK checked · route compiled. Swept clearance and timed motion are unverified.';render();
    }catch(e){checked=null;message=e.message;render();}
  });
  el('export-waypoints').addEventListener('click', () => {
    const blob=new Blob([JSON.stringify(documentValue(),null,2)],{type:'application/json'}), url=URL.createObjectURL(blob);
    const a=document.createElement('a');a.href=url;a.download=(el('path-name').value.replace(/[^a-z0-9_-]/gi,'_')||'trajectory')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
  });
  el('import-waypoints').addEventListener('click',()=>el('waypoint-file').click());
  el('waypoint-file').addEventListener('change',async () => {
    try {const file=el('waypoint-file').files[0];if(!file)return;if(file.size>262144)throw new Error('Draft file exceeds 256 KB.');importValue(JSON.parse(await file.text()));}
    catch(e){message=e.message;render();}finally{el('waypoint-file').value='';}
  });
  window.addEventListener('rua-state',renderButtons);setInterval(renderButtons,250);
  try {const saved=localStorage.getItem(storageKey);if(saved)importValue(JSON.parse(saved));}catch{message='Saved draft could not be loaded. Import a valid JSON draft or capture a new pose.';}
  render();
})();
