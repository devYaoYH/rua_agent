/* Two held controls feed a bounded local Cartesian stream; draft modes stay read-only. */
(() => {
  const el=id=>document.getElementById(id);
  const controls={xy:{node:el('virtual-joystick'),pointer:null,vector:[0,0],key:false},z:{node:el('height-joystick'),pointer:null,vector:[0,0],key:false}};
  let frame=0,lastTime=0,live=null,stopping=false,needsRelease=false;
  const held=()=>Object.values(controls).some(c=>c.pointer!==null||c.key);
  const isLive=()=>el('touch-mode').value==='live';
  function setStatus(text){el('touch-status').textContent=text;}
  function thumb(name){const v=controls[name].vector;if(name==='xy'){el('stick-thumb').setAttribute('cx',String(150+v[0]*95));el('stick-thumb').setAttribute('cy',String(150+v[1]*95));}else el('height-thumb').setAttribute('y',String(132+v[1]*90));}
  function center(){for(const name of ['xy','z']){controls[name].vector=[0,0];thumb(name);}cancelAnimationFrame(frame);frame=0;lastTime=0;}
  function setVector(name,x,y){const radius=Math.hypot(x,y);controls[name].vector=radius>.15?[x/Math.max(1,radius),y/Math.max(1,radius)]:[0,0];thumb(name);}
  function clearTouches(){for(const c of Object.values(controls)){c.pointer=null;c.key=false;}needsRelease=false;center();}
  function vector(){const xy=controls.xy.vector,z=controls.z.vector;return [-xy[1],-xy[0],-z[1]];}
  async function rpc(payload,timeout=1200){
    const response=await fetch('/api/action',{method:'POST',headers,body:JSON.stringify(payload),signal:AbortSignal.timeout(timeout)});
    const result=await response.json();if(!response.ok)throw new Error(result.error||'3D controller request failed.');return result;
  }
  async function stopLive(message){
    const previous=live;live=null;needsRelease=held();
    // A blocked gesture must not pretend the finger was released or restart
    // itself. Keep the held position visible until the operator lets go.
    if(!held())center();
    document.querySelector('.spatial-sticks').classList.toggle('input-blocked',needsRelease);
    document.querySelector('.spatial-sticks').classList.remove('live-held');
    if(!previous){if(message)setStatus(message);return;}
    clearInterval(previous.timer);previous.closed=true;stopping=true;setStatus(message||'Released. Stop requested; check measured feedback.');
    try{await rpc({action:'teleop_stop',gesture_id:previous.gesture},2000);}
    catch(error){setStatus('Stop response unavailable. Input watchdog is active; inspect the arm: '+error.message);}
    finally{stopping=false;}
  }
  async function sendInput(value){
    if(live!==value||value.inflight||!held()||needsRelease)return;
    value.inflight=true;
    try{
      await rpc({action:'teleop_update',gesture_id:value.gesture,sequence:++value.sequence,held:true,direction:vector()},800);
      if(live===value){const p=arm?.tool?.position;setStatus('LIVE X/Y/Z · held input'+(p?' · measured '+p.map((n,i)=>['X','Y','Z'][i]+' '+(n*1000).toFixed(1)).join(' / ')+' mm':''));}
    }catch(error){if(live===value)await stopLive(error.message);}
    finally{value.inflight=false;}
  }
  async function startLive(){
    if(live||stopping||needsRelease)return;
    if(!fresh()||!data?.owner||arm.mode!=='holding'||arm.interlocks.length||arm.fault||Date.now()-cameraGood>2000){needsRelease=true;setStatus('Enable manual control and restore fresh arm feedback and wrist camera before live 3D movement.');return;}
    const value={gesture:newClientId(),sequence:0,inflight:false,closed:false,timer:null};live=value;
    setStatus('Starting live 3D control…');
    try{
      await rpc({action:'teleop_start',gesture_id:value.gesture,revision:arm.revision,speed_mm_s:Number(el('draft-rate').value)},1800);
      if(live!==value||value.closed||!held())return;
      document.querySelector('.spatial-sticks').classList.add('live-held');
      await sendInput(value);if(live===value)value.timer=setInterval(()=>sendInput(value),90);
    }catch(error){if(live===value)await stopLive(error.message);}
  }
  function tick(now){
    if(!held()||isLive())return;
    const dt=lastTime?Math.min(.05,(now-lastTime)/1000):0;lastTime=now;
    const v=controls.xy.vector,rate=Number(el('draft-rate').value)*dt;
    if(Math.hypot(...v)>.15){
      const delta=el('touch-mode').value==='xy'?[-v[1]*rate,-v[0]*rate,0]:[v[0]*rate,0,-v[1]*rate];
      try{setStatus('Draft only · '+window.ruaWaypoints.moveDraft(delta));}
      catch(error){setStatus(error.message);clearTouches();return;}
    }
    frame=requestAnimationFrame(tick);
  }
  function begin(){if(isLive())startLive();else if(!frame){lastTime=0;frame=requestAnimationFrame(tick);}}
  function release(name){
    controls[name].pointer=null;controls[name].key=false;
    if(isLive())stopLive();else center();
    if(!held()){needsRelease=false;center();document.querySelector('.spatial-sticks').classList.remove('input-blocked');}
  }
  for(const name of ['xy','z']){
    const c=controls[name];
    function update(event){const b=c.node.getBoundingClientRect();setVector(name,name==='z'?0:(event.clientX-b.left-b.width/2)/(b.width*.34),(event.clientY-b.top-b.height/2)/(b.height*.34));}
    c.node.addEventListener('pointerdown',event=>{
      if(c.pointer!==null||c.key||event.button!==0)return;
      c.pointer=event.pointerId;c.node.setPointerCapture(event.pointerId);update(event);event.preventDefault();begin();
    });
    c.node.addEventListener('pointermove',event=>{if(event.pointerId===c.pointer){if(!(isLive()&&needsRelease))update(event);event.preventDefault();}});
    for(const type of ['pointerup','pointercancel','lostpointercapture'])c.node.addEventListener(type,event=>{if(event.pointerId===c.pointer)release(name);});
    c.node.addEventListener('keydown',event=>{
      const options={ArrowUp:[0,-1],ArrowDown:[0,1],ArrowLeft:[-1,0],ArrowRight:[1,0]};
      if(!options[event.key]||c.pointer!==null||(name==='z'&&!['ArrowUp','ArrowDown'].includes(event.key)))return;
      event.preventDefault();c.key=true;setVector(name,...options[event.key]);begin();
    });
    c.node.addEventListener('keyup',event=>{if(event.key.startsWith('Arrow')&&c.key){event.preventDefault();release(name);}});
    c.node.addEventListener('blur',()=>{if(c.pointer!==null||c.key)release(name);});
  }
  function cancel(){stopLive('Input canceled. Stop requested if live control was active.');clearTouches();}
  window.addEventListener('pagehide',cancel);window.addEventListener('blur',cancel);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)cancel();});
  window.addEventListener('rua-operator-action',cancel);
  el('joystick-enable').addEventListener('click',()=>{if(!el('enable').disabled)el('enable').click();});
  el('joystick-release').addEventListener('click',()=>action('release'));
  function mode(){
    cancel();const active=isLive(),xz=el('touch-mode').value==='xz';
    el('height-joystick').hidden=!active;el('joystick-enable').hidden=!active;
    const labels=xz?['+Z','−Z','−X','+X']:['+X','−X','+Y','−Y'];
    ['north','south','west','east'].forEach((name,i)=>el('stick-'+name).textContent=labels[i]);
    el('controller-mode-badge').textContent=active?'Live X/Y/Z':'Draft only';el('controller-mode-badge').className='badge'+(active?' warn':' live');
    setStatus(active?'Enable manual control, then hold X/Y and/or Z to move. Release either control to stop.':'Draft mode · joystick only edits the target.');
  }
  el('touch-mode').addEventListener('change',mode);el('draft-rate').addEventListener('change',cancel);
  for(const [id,show] of [['show-joystick',true],['show-step-pad',false]])el(id).addEventListener('click',()=>{
    cancel();el('touch-controller').hidden=!show;el('step-controller').hidden=show;el('show-joystick').setAttribute('aria-pressed',String(show));el('show-step-pad').setAttribute('aria-pressed',String(!show));
  });
  setInterval(()=>{
    el('joystick-enable').disabled=el('enable').disabled;
    el('joystick-release').disabled=!data?.owner;
    el('joystick-enable').textContent=data?.owner?'Manual control enabled · hold sticks to move':'Enable & hold for 3D control';
    if(!live&&data?.teleop?.notice?.startsWith('3D stopped:'))setStatus(data.teleop.notice);
  },200);
  mode();
})();
