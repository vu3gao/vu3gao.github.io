// camera_index.h
// The whole web UI as plain HTML strings (served by app_httpd.cpp). Edit freely.
#pragma once

// ---- Heading above the video and browser tab title: put your call sign here ----
#define PAGE_TITLE "ESP32-CAM &middot; VU3GAO"

static const char INDEX_HTML[] = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0a1628">
<title>)HTML" PAGE_TITLE R"HTML(</title>
<style>
:root{--bg1:#0a1628;--bg2:#12284a;--blue:#1e88e5;--blue2:#42a5f5;--blue3:#1565c0;--text:#e6f0ff;--muted:#8fa8cc;--line:#244a7c}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html{background:var(--bg1)}
body{margin:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Arial,sans-serif;color:var(--text);
background:radial-gradient(1200px 600px at 50% -10%,#173a6b 0%,var(--bg1) 60%) no-repeat fixed}
/* One screen, no scrolling: the video row takes whatever height the other rows leave over. */
.app{height:100vh;height:100dvh;max-width:900px;margin:0 auto;display:grid;gap:8px;
padding:max(8px,env(safe-area-inset-top)) max(10px,env(safe-area-inset-right)) max(10px,env(safe-area-inset-bottom)) max(10px,env(safe-area-inset-left));
grid-template-columns:minmax(0,1fr);grid-template-rows:auto minmax(140px,1fr) auto auto;
grid-template-areas:"head" "video" "ctrl" "slide"}
h1{grid-area:head;margin:0;padding:2px 0;font-size:16px;font-weight:600;text-align:center;letter-spacing:.3px}
.stage{grid-area:video;position:relative}
.view{position:absolute;top:0;bottom:0;left:0;right:0;margin:auto;width:100%;aspect-ratio:4/3;max-height:100%;
background:#000;border:1px solid var(--line);border-radius:14px;overflow:hidden;box-shadow:0 10px 32px rgba(0,0,0,.45)}
.view img{position:absolute;top:0;left:0;width:100%;height:100%;object-fit:contain}
.msg{position:absolute;top:0;left:0;right:0;bottom:0;display:flex;align-items:center;justify-content:center;padding:12px;text-align:center;font-size:13px;line-height:1.45;color:var(--muted);pointer-events:none}
.msg:empty{display:none}
.badge{position:absolute;left:8px;top:8px;padding:2px 9px;font-size:11px;font-weight:700;letter-spacing:.6px;border-radius:999px;background:rgba(10,22,40,.75);border:1px solid var(--line);color:var(--text)}
.badge.live{background:var(--blue);border-color:var(--blue2)}
.controls{grid-area:ctrl;display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px}
/* buttons and slider are exactly as wide as the picture (--vw is set by the script) */
.controls,.slider{width:var(--vw,100%);justify-self:center}
button{height:44px;padding:0 4px;border:0;border-radius:12px;font-size:14px;font-weight:600;line-height:1.15;color:#fff;background:var(--blue);cursor:pointer;touch-action:manipulation;user-select:none;-webkit-user-select:none}
button:hover{background:var(--blue2)}
button:active{background:var(--blue3)}
button:disabled{background:#3a557f;color:#9db3d4;cursor:default}
button.on{background:#90caf9;color:#0a1628;box-shadow:0 0 0 3px rgba(144,202,249,.35)}
.slider{grid-area:slide;padding:8px 12px 6px;background:var(--bg2);border:1px solid var(--line);border-radius:12px}
.slider label{display:flex;justify-content:space-between;font-size:13px;color:var(--muted);margin-bottom:2px}
.slider output{color:var(--text);font-weight:600}
input[type=range]{display:block;width:100%;height:26px;margin:0;accent-color:var(--blue2)}
@media(max-width:340px){.controls{grid-template-columns:repeat(2,minmax(0,1fr))}}
/* Phone held sideways: picture on the left, heading + controls in a column on the right. */
@media(orientation:landscape) and (max-height:540px){
.app{max-width:none;grid-template-columns:minmax(0,1fr) 230px;grid-template-rows:auto auto auto minmax(0,1fr);
grid-template-areas:"video head" "video ctrl" "video slide" "video ."}
.controls{grid-template-columns:repeat(2,minmax(0,1fr))}
.controls,.slider{width:auto;justify-self:stretch}
}
</style>
</head>
<body>
<div class="app">
<h1>)HTML" PAGE_TITLE R"HTML(</h1>
<div class="stage" id="stage">
<div class="view" id="view">
<img id="video" alt="Camera view" src="data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw==">
<div id="msg" class="msg">Connecting&hellip;</div>
<div id="badge" class="badge">CONNECTING</div>
</div>
</div>
<div class="controls">
<button id="bStill">Get Still</button>
<button id="bStream">Stop Stream</button>
<button id="bSave">Save to Local</button>
<button id="bFlash" aria-pressed="false">LED On</button>
</div>
<div class="slider">
<label for="duty"><span>LED intensity</span><output id="pct">25%</output></label>
<input id="duty" type="range" min="0" max="255" value="64">
</div>
</div>
<script>
(function(){
'use strict';
var $=function(id){return document.getElementById(id);};
var app=document.querySelector('.app'),stage=$('stage'),view=$('view'),img=$('video'),msg=$('msg'),badge=$('badge'),bStill=$('bStill'),bStream=$('bStream'),
    bSave=$('bSave'),bFlash=$('bFlash'),duty=$('duty'),pct=$('pct');
var STREAM='http://'+location.hostname+':81/stream';
var BLANK='data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw==';
var wantStream=true,live=false,hidden=document.hidden,retries=0;
var waitT=0,retryT=0,noteT=0,stillBlob=null,stillUrl=null,busy=false;
var flashOn=false,fBusy=false,fPend=null,fTimer=0,drag=false,fps=0,noting=false;

function say(t){msg.textContent=t||'';}
function tag(t,c){badge.textContent=t;badge.className='badge'+(c?' '+c:'');}
function paint(){
  if(live)tag(fps>0?'LIVE \u00b7 '+fps.toFixed(1)+' fps':'LIVE','live');
  else if(stillBlob)tag('STILL');
  else if(wantStream)tag('CONNECTING');
  else tag('STOPPED');
}
function note(t){tag(t);noting=true;clearTimeout(noteT);noteT=setTimeout(function(){noting=false;paint();},2000);}
function ui(){bStream.textContent=wantStream?'Stop Stream':'Start Stream';}
function clearStill(){if(stillUrl){URL.revokeObjectURL(stillUrl);stillUrl=null;}stillBlob=null;}

/* Closing the image connection frees the camera's single stream slot immediately. */
function detach(){
  img.onload=null;img.onerror=null;img.src=BLANK;
  live=false;clearTimeout(waitT);clearTimeout(retryT);
}
function openStream(){
  clearTimeout(waitT);
  img.src=STREAM+'?t='+Date.now();
  waitT=setTimeout(function(){
    if(wantStream&&!live)say('Waiting for the camera\u2026 only one device can watch the live stream at a time.');
  },8000);
}
function startStream(){
  detach();clearStill();
  wantStream=true;retries=0;ui();
  say('Connecting\u2026');paint();
  img.onload=function(){
    if(live)return;
    live=true;retries=0;clearTimeout(waitT);say('');paint();
  };
  img.onerror=function(){
    live=false;
    if(!wantStream||hidden)return;
    retries++;
    if(retries>5){
      detach();wantStream=false;ui();
      tag('OFFLINE');say('Stream unavailable. Press Start Stream to try again.');
      return;
    }
    tag('RECONNECTING');say('Reconnecting\u2026');
    clearTimeout(retryT);
    retryT=setTimeout(function(){if(wantStream&&!hidden)openStream();},1500*retries);
  };
  openStream();
}
function stopStream(){
  wantStream=false;detach();ui();paint();say('Stream stopped');
}

async function fetchJpeg(){
  var ctl=new AbortController(),t=setTimeout(function(){ctl.abort();},10000);
  try{
    var r=await fetch('/capture?t='+Date.now(),{cache:'no-store',signal:ctl.signal});
    if(!r.ok)throw new Error('HTTP '+r.status);
    return await r.blob();
  }finally{clearTimeout(t);}
}
function fileName(){
  var d=new Date(),p=function(n){return String(n).padStart(2,'0');};
  return 'esp32cam_'+d.getFullYear()+p(d.getMonth()+1)+p(d.getDate())+'_'+p(d.getHours())+p(d.getMinutes())+p(d.getSeconds())+'.jpg';
}
async function getStill(){
  if(busy)return;
  busy=true;bStill.disabled=true;
  try{
    var b=await fetchJpeg();            /* a failed capture leaves the live view untouched */
    wantStream=false;detach();ui();clearStill();
    stillBlob=b;stillUrl=URL.createObjectURL(b);
    img.src=stillUrl;say('');paint();
  }catch(e){note('CAPTURE FAILED');}
  finally{busy=false;bStill.disabled=false;}
}
async function saveLocal(){
  if(busy)return;
  busy=true;bSave.disabled=true;
  try{
    var b=stillBlob||await fetchJpeg(); /* live view: save a fresh frame; still view: save that still */
    var u=URL.createObjectURL(b),a=document.createElement('a');
    a.href=u;a.download=fileName();
    document.body.appendChild(a);a.click();a.remove();
    setTimeout(function(){URL.revokeObjectURL(u);},10000);
    note('SAVED');
  }catch(e){note('SAVE FAILED');}
  finally{busy=false;bSave.disabled=false;}
}

/* LED (the flash LED): requests are coalesced, so dragging the slider never floods the camera. */
function showFlash(s,init){
  flashOn=!!s.on;
  fps=+s.fps||0;
  if(live&&!noting)paint();
  if(init||(!drag&&!fPend&&!fBusy&&!fTimer))duty.value=s.duty;
  pct.textContent=Math.round(duty.value*100/255)+'%';
  bFlash.textContent=flashOn?'LED Off':'LED On';
  bFlash.classList.toggle('on',flashOn);
  bFlash.setAttribute('aria-pressed',flashOn?'true':'false');
}
function pump(){
  if(fBusy||!fPend)return;
  var p=fPend,q=[];fPend=null;fBusy=true;
  if(p.on!==undefined)q.push('on='+(p.on?1:0));
  if(p.duty!==undefined)q.push('duty='+p.duty);
  fetch('/flash?'+q.join('&'),{cache:'no-store'})
    .then(function(r){if(!r.ok)throw new Error('HTTP '+r.status);return r.json();})
    .then(function(s){showFlash(s,false);})
    .catch(function(){note('LED ERROR');})
    .then(function(){fBusy=false;pump();});
}
function setFlash(p){fPend=Object.assign(fPend||{},p);pump();}
function refreshFlash(init){
  fetch('/status',{cache:'no-store'})
    .then(function(r){return r.json();})
    .then(function(s){showFlash(s,init);})
    .catch(function(){});
}

bStill.onclick=getStill;
bSave.onclick=saveLocal;
bStream.onclick=function(){if(wantStream)stopStream();else startStream();};
bFlash.onclick=function(){setFlash({on:!flashOn});};
duty.oninput=function(){
  pct.textContent=Math.round(duty.value*100/255)+'%';
  clearTimeout(fTimer);
  fTimer=setTimeout(function(){fTimer=0;setFlash({duty:+duty.value});},80);
};
duty.onchange=function(){clearTimeout(fTimer);fTimer=0;setFlash({duty:+duty.value});};
duty.addEventListener('pointerdown',function(){drag=true;});
window.addEventListener('pointerup',function(){drag=false;});
window.addEventListener('pointercancel',function(){drag=false;});

/* Do not hold the single stream slot while the tab is in the background or closed. */
document.addEventListener('visibilitychange',function(){
  hidden=document.hidden;
  if(hidden){if(wantStream)detach();}
  else{refreshFlash(false);if(wantStream)startStream();}
});
window.addEventListener('pagehide',function(){img.onload=null;img.onerror=null;img.src=BLANK;});
window.addEventListener('pageshow',function(e){if(e.persisted&&wantStream)startStream();});
setInterval(function(){if(!hidden)refreshFlash(false);},5000);

/* Fit the 4:3 picture into whatever space is left between heading and controls,
   so that everything is visible without scrolling; buttons and slider take its width. */
function fit(){
  var aw=stage.clientWidth,ah=stage.clientHeight;
  if(aw<2||ah<2)return;
  var w=Math.min(aw,ah*4/3);
  view.style.width=Math.floor(w)+'px';
  view.style.height=Math.floor(w*3/4)+'px';
  app.style.setProperty('--vw',Math.floor(w)+'px');  /* buttons + slider follow the picture width */
}
window.addEventListener('resize',fit);
window.addEventListener('orientationchange',function(){setTimeout(fit,150);});
if(window.ResizeObserver)new ResizeObserver(fit).observe(stage);
if(window.visualViewport)window.visualViewport.addEventListener('resize',fit);
fit();

refreshFlash(true);
if(!hidden)startStream();
})();
</script>
</body>
</html>
)HTML";
