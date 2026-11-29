/* Audio is transcribed by Gemini; only a reviewed, bounded intent can act. */
(() => {
  const el=id=>document.getElementById(id);
  let reviewed=null, expires=0, serial=0, busy=false, applying=false, recording=null, upload=null;
  const supported=()=>window.isSecureContext&&navigator.mediaDevices?.getUserMedia&&window.MediaRecorder;
  function status(text){el('voice-status').textContent=text;}
  function discardReview(){reviewed=null;expires=0;el('voice-review-card').hidden=true;}
  function cancelRecording(){
    if(!recording)return;
    const active=recording;recording=null;active.discard=true;clearTimeout(active.limit);clearInterval(active.clock);
    if(active.recorder?.state==='recording')active.recorder.stop();
    active.stream?.getTracks().forEach(track=>track.stop());
  }
  function cancel(text='Command canceled. Microphone off.'){
    serial++;upload?.abort();upload=null;busy=false;cancelRecording();
    if(reviewed?.confirmation_token)api({action:'voice_cancel',confirmation_token:reviewed.confirmation_token}).catch(()=>{});
    discardReview();status(text);render();
  }
  function render(){
    const active=!!recording;
    el('voice-record').textContent=active?'Finish recording':'Record command';
    el('voice-record').disabled=busy||applying||(!active&&(!supported()||!data?.gemini?.configured));
    el('voice-review').disabled=busy||active||applying||!el('voice-text').value.trim();
    el('voice-text').disabled=busy||active||applying;
    el('voice-cancel').disabled=applying;
    el('microphone-state').textContent=active?(recording.recorder?'Recording':'Requesting mic'):'Mic off';
    el('microphone-state').className='badge'+(active?' warn':'');
    if(reviewed){
      const motion=!!reviewed.confirmation_token, left=Math.max(0,Math.ceil((expires-Date.now())/1000));
      el('voice-apply').textContent=motion?'Confirm live step':'Apply to panel';
      el('voice-apply').disabled=busy||applying||active||pending||!!data?.busy||(motion&&(!left||!fresh()||!data?.owner||arm?.mode!=='holding'||arm?.interlocks.length||arm?.fault||Date.now()-cameraGood>2000));
      el('voice-expiry').textContent=motion?(left?`One live step · expires in ${left}s. Check the wrist view before confirming.`:'Expired. Review the command again.'):'This command edits or inspects the plan. It does not enable or move the arm.';
    }
    if(!supported()&&!active&&!busy&&!reviewed)el('microphone-state').textContent=window.isSecureContext?'Type a command':'HTTPS needed for mic';
  }
  async function prepare(text){
    if(applying||pending)return;
    cancel('Reviewing command…');el('voice-text').value=text;busy=true;render();const request=serial;
    try{
      const result=await api({action:'voice_review',text,revision:arm?.revision});
      if(request!==serial)return;
      if(result.intent.kind==='stop'){busy=false;await action('stop');status('Stop requested. Check operator feedback.');return;}
      if(result.intent.kind==='cancel'){cancel();return;}
      reviewed=result;expires=Date.now()+(result.expires_in_seconds||0)*1000;
      el('voice-intent').textContent=result.intent.label;el('voice-review-card').hidden=false;
      status(result.confirmation_token?'Live command prepared. Tap Confirm live step to execute once.':'Command understood. Apply it when ready.');
    }catch(error){if(request===serial)status(error.message);}
    finally{if(request===serial){busy=false;render();}}
  }
  async function apply(){
    if(!reviewed||el('voice-apply').disabled)return;
    const value=reviewed;discardReview();applying=true;render();
    try{
      if(value.confirmation_token){
        pending=true;window.renderButtons();
        const result=await api({action:'voice_confirm',confirmation_token:value.confirmation_token});
        status(`Live step: ${result.outcome}. Verify the actual result in the wrist view.`);await poll();
      }else if(value.intent.kind==='draft_move'){
        const position=window.ruaWaypoints.moveDraft(value.intent.delta_mm);status(`Draft updated · ${position}. Arm did not move.`);
      }else if(value.intent.kind==='analyze_task'){
        if(el('gemini-analyze').disabled)throw new Error('Gemini inspection is unavailable. Check the API key and live feedback.');
        el('gemini-task').value=value.intent.task;el('gemini-analyze').click();status('Gemini inspection requested. Review its proposal separately.');
      }else{window.ruaWaypoints.command(value.intent.kind);status('Requested operation. Check the trajectory pad for its result.');}
    }catch(error){status(error.message);}
    finally{if(value.confirmation_token){pending=false;window.renderButtons();}applying=false;render();}
  }
  async function sendAudio(blob, request){
    if(request!==serial)return;
    if(!blob.size||blob.size>2*1024*1024){status('Recording is empty or exceeds 2 MB. Record a shorter command.');render();return;}
    busy=true;upload=new AbortController();render();status('Microphone off. Gemini is transcribing the clip…');
    const timeout=setTimeout(()=>upload?.abort(),42000);
    try{
      const response=await fetch('/api/voice/transcribe',{method:'POST',headers:{...headers,'Content-Type':blob.type},body:blob,signal:upload.signal});
      const value=await response.json();if(!response.ok)throw new Error(value.error||'Transcription failed.');
      if(request!==serial)return;
      el('voice-text').value=value.transcript;busy=false;await prepare(value.transcript);
    }catch(error){if(request===serial)status(error.name==='AbortError'?'Transcription canceled or timed out. Type the command or try again.':error.message);}
    finally{clearTimeout(timeout);if(request===serial){busy=false;upload=null;render();}}
  }
  async function startRecording(){
    if(recording){if(recording.recorder?.state==='recording')recording.recorder.stop();else cancel();return;}
    cancel();const request=serial, active={discard:false,chunks:[],bytes:0};recording=active;render();
    try{
      const stream=await navigator.mediaDevices.getUserMedia({audio:{echoCancellation:true,noiseSuppression:true},video:false});
      if(request!==serial||active.discard){stream.getTracks().forEach(track=>track.stop());return;}
      active.stream=stream;
      const mime=['audio/webm;codecs=opus','audio/ogg;codecs=opus','audio/mp4'].find(type=>MediaRecorder.isTypeSupported(type));
      const recorder=new MediaRecorder(stream,{...(mime?{mimeType:mime}:{}),audioBitsPerSecond:64000});active.recorder=recorder;
      recorder.ondataavailable=event=>{if(event.data.size){active.chunks.push(event.data);active.bytes+=event.data.size;if(active.bytes>2*1024*1024)cancel('Recording too large. Try a shorter command.');}};
      recorder.onerror=()=>cancel('Microphone recording failed. Type the command or try again.');
      recorder.onstop=()=>{
        clearTimeout(active.limit);clearInterval(active.clock);stream.getTracks().forEach(track=>track.stop());
        if(recording===active)recording=null;
        if(!active.discard&&request===serial)sendAudio(new Blob(active.chunks,{type:recorder.mimeType}),request);
        render();
      };
      recorder.start(250);active.started=Date.now();
      active.limit=setTimeout(()=>{if(recorder.state==='recording')recorder.stop();},15000);
      active.clock=setInterval(()=>status(`Recording ${((Date.now()-active.started)/1000).toFixed(1)} / 15 seconds. Tap Finish recording to send to Gemini.`),250);
      render();
    }catch(error){if(request===serial)cancel(error.name==='NotAllowedError'?'Microphone permission denied. Allow it in Safari settings or type a command.':error.message);}
  }
  el('voice-record').addEventListener('click',startRecording);
  el('voice-review').addEventListener('click',()=>prepare(el('voice-text').value));
  el('voice-apply').addEventListener('click',apply);
  el('voice-cancel').addEventListener('click',()=>cancel());
  el('voice-text').addEventListener('input',()=>{cancel('Text changed. Review the command before applying.');render();});
  window.addEventListener('rua-operator-action',()=>cancel('Operator action canceled the pending voice review.'));
  window.addEventListener('pagehide',()=>cancel());
  document.addEventListener('visibilitychange',()=>{if(document.hidden)cancel();});
  window.ruaVoice={prepare};
  setInterval(render,200);render();
})();
