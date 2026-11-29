const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const {webcrypto}=require('node:crypto');
const assets=path.join(__dirname,'..','arm_panel');

test('plain HTTP startup needs no secure-context randomUUID API',()=>{
  const source=fs.readFileSync(path.join(assets,'panel.js'),'utf8').split('const headers =')[0];
  const context=vm.createContext({crypto:{getRandomValues:webcrypto.getRandomValues.bind(webcrypto)},
    document:{querySelector:()=>({content:'test-token'})},Uint8Array});
  vm.runInContext(source,context);
  const ids=new Set(Array.from({length:100},()=>vm.runInContext('newClientId()',context)));
  assert.equal(ids.size,100);
  for(const id of ids)assert.match(id,/^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/);
});

function joystick(){
  const elements=new Map(),frames=new Map(),moves=[],reviews=[],requests=[],intervals=[];let sequence=0,failAction=null;
  function element(id){
    if(!elements.has(id))elements.set(id,{value:'',hidden:false,disabled:false,textContent:'',handlers:{},attrs:{},
      addEventListener(type,fn){this.handlers[type]=fn;},setAttribute(k,v){this.attrs[k]=v;},setPointerCapture(){},
      getBoundingClientRect:()=>({left:0,top:0,width:300,height:300})});
    return elements.get(id);
  }
  const window={handlers:{},addEventListener(type,fn){this.handlers[type]=fn;},
    ruaWaypoints:{moveDraft:delta=>{moves.push(delta);return 'synthetic position';}},
    ruaVoice:{prepare:text=>reviews.push(text)}};
  const document={hidden:false,handlers:{},getElementById:element,addEventListener(type,fn){this.handlers[type]=fn;},querySelector:()=>({classList:{add(){},remove(){},toggle(){}}})};
  element('touch-mode').value='xy';element('draft-rate').value='5';
  vm.runInNewContext(fs.readFileSync(path.join(assets,'touch.js'),'utf8'),{window,document,
    fresh:()=>true,data:{owner:true},arm:{mode:'holding',interlocks:[],fault:null,revision:1},cameraGood:Date.now(),headers:{},AbortSignal,
    newClientId:()=>`synthetic-gesture-${++sequence}`,
    fetch:async(url,options)=>{const request=JSON.parse(options.body);requests.push(request);if(request.action===failAction){failAction=null;throw new Error('Synthetic tracking stop');}return {ok:true,json:async()=>({accepted:true})};},
    setInterval:fn=>{intervals.push(fn);return intervals.length;},clearInterval:()=>{},
    requestAnimationFrame:fn=>{const id=++sequence;frames.set(id,fn);return id;},cancelAnimationFrame:id=>frames.delete(id)});
  const stick=element('virtual-joystick');
  const event=(type,extra={})=>stick.handlers[type]({pointerId:1,button:0,clientX:150,clientY:48,preventDefault(){},...extra});
  const tick=time=>{const batch=[...frames.values()];frames.clear();for(const fn of batch)fn(time);};
  const zEvent=(type,extra={})=>element('height-joystick').handlers[type]({pointerId:2,button:0,clientX:150,clientY:48,preventDefault(){},...extra});
  return {element,window,document,event,zEvent,tick,frames,moves,reviews,requests,intervals,failNext:action=>{failAction=action;}};
}

test('joystick limits frame displacement, ignores another finger and centers on cancel',()=>{
  const j=joystick();j.event('pointerdown');j.tick(100);j.tick(1100);
  assert.ok(j.moves.length>0);assert.ok(j.moves.every(delta=>Math.hypot(...delta)<=.251));
  const count=j.frames.size;j.event('pointerdown',{pointerId:2});assert.equal(j.frames.size,count);
  j.event('pointercancel');assert.equal(j.frames.size,0);
  assert.equal(j.element('stick-thumb').attrs.cx,'150');assert.equal(j.element('stick-thumb').attrs.cy,'150');
  assert.equal(j.reviews.length,0);
});

test('live controls combine XY and Z, and releasing either stops without restarting',async()=>{
  const j=joystick();j.element('touch-mode').value='live';j.element('touch-mode').handlers.change();
  j.event('pointerdown');await new Promise(setImmediate);j.zEvent('pointerdown');
  j.intervals.at(-1)();await new Promise(setImmediate);
  assert.ok(j.requests.some(r=>r.action==='teleop_update'&&r.direction[0]>0&&r.direction[2]>0));
  j.zEvent('pointerup');await new Promise(setImmediate);
  assert.equal(j.requests.at(-1).action,'teleop_stop');
  j.event('pointermove',{clientX:200});await new Promise(setImmediate);
  assert.equal(j.requests.filter(r=>r.action==='teleop_start').length,1);
  assert.equal(j.moves.length,0);
  j.event('pointerup');
});

test('hiding the page ends a live gesture and clears held inputs',async()=>{
  const j=joystick();j.element('touch-mode').value='live';j.element('touch-mode').handlers.change();
  j.event('pointerdown');await new Promise(setImmediate);
  j.document.hidden=true;j.document.handlers.visibilitychange();await new Promise(setImmediate);
  assert.equal(j.requests.at(-1).action,'teleop_stop');assert.equal(j.frames.size,0);
});

test('backend stop leaves a held stick visibly blocked until physical release',async()=>{
  const j=joystick();j.element('touch-mode').value='live';j.element('touch-mode').handlers.change();
  j.event('pointerdown');await new Promise(setImmediate);
  j.failNext('teleop_update');j.intervals.at(-1)();await new Promise(setImmediate);
  assert.notEqual(j.element('stick-thumb').attrs.cy,'150');
  assert.match(j.element('touch-status').textContent,/Synthetic tracking stop/);
  j.event('pointermove',{clientX:200});await new Promise(setImmediate);
  assert.equal(j.requests.filter(r=>r.action==='teleop_start').length,1);
  j.event('pointerup');
  assert.equal(j.element('stick-thumb').attrs.cy,'150');
});
