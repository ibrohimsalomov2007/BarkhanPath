// Barkhan's Pathing web page. The robot serves this exactly as written.
// Edit the HTML between the BPHTML markers, then re-upload the sketch.
#pragma once

static const char kWebUi[] = R"BPHTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Barkhan's Pathing</title>
<style>
:root{--bg:#0e1217;--panel:#161c23;--panel2:#1d252e;--line:#2a3440;--text:#e3e9ef;--dim:#8b98a5;--acc:#3fb6ff;--ok:#3ecf8e;--warn:#f5b041;--bad:#ff5c5c;--l:#3fb6ff;--r:#ff9e3d}
*{box-sizing:border-box}
html,body{margin:0;background:var(--bg);color:var(--text);font:14px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{position:sticky;top:0;z-index:5;display:flex;align-items:center;gap:12px;padding:8px 14px;background:#0b0f13;border-bottom:1px solid var(--line);flex-wrap:wrap}
.logo{font-weight:700;font-size:17px}.logo span{color:var(--acc)}
.pill{padding:3px 10px;border-radius:99px;background:var(--panel2);color:var(--dim);font-size:12px;white-space:nowrap}
.pill.on{color:var(--ok)}.pill.off{color:var(--bad)}.pill.warn{color:var(--warn)}
.mono{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:var(--dim)}
.spacer{flex:1}
button{background:var(--panel2);color:var(--text);border:1px solid var(--line);border-radius:7px;padding:7px 12px;font:inherit;cursor:pointer;user-select:none;-webkit-user-select:none;touch-action:manipulation}
button:hover{border-color:var(--acc)}button.pri{background:var(--acc);color:#04121d;border-color:var(--acc);font-weight:600}
button.stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700;padding:8px 18px}
button.sm{padding:4px 9px;font-size:12px}button:disabled{opacity:.4;cursor:default}
nav{display:flex;gap:2px;padding:0 14px;background:#0b0f13;border-bottom:1px solid var(--line);overflow-x:auto}
nav button{background:none;border:none;border-bottom:2px solid transparent;border-radius:0;padding:10px 14px;color:var(--dim);white-space:nowrap}
nav button.act{color:var(--text);border-bottom-color:var(--acc)}
main{padding:14px;max-width:1400px;margin:0 auto}
.tab{display:none}.tab.act{display:block}
.grid{display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(330px,1fr))}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:14px}
.card h3{margin:0 0 4px;font-size:15px}.hint{margin:0 0 10px;color:var(--dim);font-size:12.5px}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin:6px 0}
label.f{display:flex;flex-direction:column;gap:3px;font-size:12px;color:var(--dim);min-width:80px;flex:1}
input,select{background:#0b0f13;color:var(--text);border:1px solid var(--line);border-radius:6px;padding:6px 8px;font:inherit;width:100%}
input[type=checkbox]{width:auto}input[type=range]{padding:0}
input:focus,select:focus{outline:none;border-color:var(--acc)}
.chk{display:flex;align-items:center;gap:6px;font-size:13px}
.kv{display:grid;grid-template-columns:auto 1fr auto 1fr;gap:4px 12px;font-family:ui-monospace,Consolas,monospace;font-size:13px}
.kv b{color:var(--dim);font-weight:400}
.warn{color:var(--warn)}.bad{color:var(--bad)}.ok{color:var(--ok)}
canvas{display:block;width:100%;background:#0b0f13;border:1px solid var(--line);border-radius:8px}
.plot{height:180px}
.sub{font-size:12px;color:var(--dim);margin:12px 0 4px;text-transform:uppercase;letter-spacing:.6px}
.box{border:1px solid var(--line);border-radius:8px;padding:10px;margin-top:8px}
.box .name{font-weight:600}
#log{margin-top:14px;max-height:130px;overflow:auto;font-family:ui-monospace,Consolas,monospace;font-size:12px;color:var(--dim);background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:8px}
#toast{position:fixed;bottom:18px;left:50%;transform:translateX(-50%);background:var(--panel2);border:1px solid var(--line);padding:10px 16px;border-radius:8px;opacity:0;transition:opacity .2s;pointer-events:none;z-index:20;max-width:90vw}
#toast.show{opacity:1}
.fieldwrap{display:grid;grid-template-columns:1fr 300px;gap:14px}
@media (max-width:900px){.fieldwrap{grid-template-columns:1fr}}
#field{height:560px;touch-action:none}
.seg{display:flex;border:1px solid var(--line);border-radius:7px;overflow:hidden}
.seg button{border:none;border-radius:0;flex:1}.seg button.act{background:var(--acc);color:#04121d}
.joy{width:220px;height:220px;max-width:100%;touch-action:none;border-radius:50%}
.joyx{width:220px;height:70px;max-width:100%;touch-action:none;border-radius:35px}
textarea{width:100%;height:240px;background:#0b0f13;color:var(--text);border:1px solid var(--line);border-radius:6px;font:12px ui-monospace,Consolas,monospace;padding:8px}
.steps{display:flex;flex-direction:column;gap:8px}
.step{display:grid;grid-template-columns:28px 1fr auto;gap:10px;align-items:start;border:1px solid var(--line);border-radius:8px;padding:10px;background:var(--panel)}
.step .n{width:26px;height:26px;border-radius:50%;background:var(--panel2);display:flex;align-items:center;justify-content:center;font-weight:700;font-size:12px;color:var(--dim)}
.step.done .n{background:var(--ok);color:#04121d}.step.fail .n{background:var(--bad);color:#fff}.step.run .n{background:var(--acc);color:#04121d}
.step.skip{opacity:.45}
.step h4{margin:0;font-size:14px}.step .res{font-family:ui-monospace,Consolas,monospace;font-size:12px;margin-top:4px}
.step .ins{display:flex;gap:6px;margin-top:6px;flex-wrap:wrap}.step .ins label{max-width:150px}
table.const{width:100%;border-collapse:collapse;font-size:13px}
table.const td{padding:4px 6px;border-bottom:1px solid var(--line)}table.const td:first-child{color:var(--dim);font-family:ui-monospace,monospace;font-size:12px}
table.const input{max-width:140px}
.wheelpic{display:grid;grid-template-columns:1fr 1fr;gap:6px;max-width:220px;margin:8px 0}
.wheelpic div{border:1px solid var(--line);border-radius:6px;padding:8px;text-align:center;font-size:12px;color:var(--dim)}
.wheelpic div.hl{border-color:var(--acc);color:var(--text);background:rgba(63,182,255,.12)}
</style>
</head>
<body>
<header>
  <div class="logo">Barkhan's <span>Pathing</span></div>
  <span id="conn" class="pill off">disconnected</span>
  <span id="modePill" class="pill">idle</span>
  <span class="mono" id="poseTxt">x 0.000 y 0.000 h 0.0°</span>
  <div class="spacer"></div>
  <span id="dirty" class="pill warn" style="display:none">unsaved changes</span>
  <button class="stop" id="stopBtn" title="Space bar">STOP</button>
</header>
<nav>
  <button data-tab="drive" class="act">Drive</button>
  <button data-tab="setup">Setup</button>
  <button data-tab="tune">Tune</button>
  <button data-tab="tests">Tests</button>
  <button data-tab="path">Paths</button>
  <button data-tab="const">Constants</button>
</nav>
<main>

<!-- ======================= DRIVE ======================= -->
<section class="tab act" id="tab-drive">
<div class="grid">
  <div class="card">
    <h3>Drive</h3>
    <p class="hint" id="driveHint">Drag the joystick, or use the keyboard. The robot stops by itself if this page loses contact.</p>
    <div class="row"><label class="f">Speed <input type="range" id="speed" min="0.1" max="1" step="0.05" value="0.5"></label><span id="speedTxt" class="pill">50%</span></div>
    <div class="row" style="justify-content:center;flex-direction:column;align-items:center">
      <canvas id="joy" class="joy" width="220" height="220"></canvas>
      <div id="turnWrap" style="display:none;margin-top:10px;text-align:center"><div class="hint">turn</div><canvas id="joyT" class="joyx" width="220" height="70"></canvas></div>
    </div>
  </div>
  <div class="card">
    <h3>Live</h3>
    <div class="kv">
      <b>x</b><span id="lx">0</span><b>y</b><span id="ly">0</span>
      <b>heading</b><span id="lh">0</span><b>IMU</b><span id="limu">–</span>
      <b>fwd vel</b><span id="lvx">0</span><b>strafe vel</b><span id="lvy">0</span>
      <b id="tk0n">enc 1</b><span id="tk0">0</span><b id="tk1n">enc 2</b><span id="tk1">0</span>
      <b id="tk2n">enc 3</b><span id="tk2">0</span><b>wheels</b><span id="lw">–</span>
    </div>
    <div class="row"><button class="sm" id="resetPose1">Reset position to 0,0,0°</button></div>
    <div class="sub">Velocity</div>
    <canvas class="plot" id="plotDrive"></canvas>
  </div>
</div>
</section>

<!-- ======================= SETUP ======================= -->
<section class="tab" id="tab-setup">
<div class="grid">
  <div class="card">
    <h3>Robot</h3>
    <p class="hint" id="boardInfo">Board: –</p>
    <label class="f">Drivetrain
      <select id="drive"><option value="0">Tank – 2 motors</option><option value="1">Tank – 4 motors</option><option value="2">Mecanum – 4 motors</option><option disabled>Swerve – coming soon</option></select></label>
    <label class="f" style="margin-top:8px">PWM frequency (Hz)<input type="number" id="pwmFreq"></label>
    <label class="chk" style="margin-top:8px"><input type="checkbox" id="slowDecay"> Brake between PWM pulses (slow decay)</label>
    <p class="hint">Keep this on: Foresight brakes by asking for less power than the robot's speed. It uses two PWM pins per motor.</p>
  </div>
  <div class="card">
    <h3>Motors</h3>
    <p class="hint">L298N with the ENA/ENB jumper still on → “Two PWM pins”.</p>
    <div id="motorCfg"></div>
  </div>
  <div class="card">
    <h3>Position tracking (localizer)</h3>
    <label class="f">Type<select id="locType">
      <option value="0">Encoders on the drive motors (tank)</option>
      <option value="1">Two odometry pods + IMU</option>
      <option value="2">Three odometry pods</option>
      <option value="3">Three odometry pods + IMU</option></select></label>
    <div id="encCfg"></div>
    <div class="sub">IMU</div>
    <div class="row">
      <label class="f">Model<select id="imuType"><option value="0">None</option><option value="1">BNO055</option><option value="2">MPU6050</option></select></label>
      <label class="f">SDA pin<input type="number" id="imuSda"></label>
      <label class="f">SCL pin<input type="number" id="imuScl"></label>
    </div>
    <p class="hint" id="imuState"></p>
  </div>
  <div class="card">
    <h3>WiFi</h3>
    <label class="f">Mode<select id="wifiMode"><option value="0">Robot makes its own network</option><option value="1">Join my WiFi network</option></select></label>
    <div class="row"><label class="f">Robot network name<input id="apSsid"></label><label class="f">Robot network password (8+)<input id="apPass"></label></div>
    <div class="row"><label class="f">My WiFi name<input id="ssid"></label><label class="f">My WiFi password<input id="pass" type="password"></label></div>
    <label class="f">Hostname (http://NAME.local)<input id="host"></label>
  </div>
</div>
<div class="row" style="margin-top:14px">
  <button class="pri" id="saveHw">Save &amp; reboot</button>
  <span id="pinSummary" style="font-size:12px"></span>
  <div class="spacer"></div>
  <button id="factory">Factory reset</button>
</div>
</section>

<!-- ======================= TUNE ======================= -->
<section class="tab" id="tab-tune">
<p class="hint">The same procedure as Pedro Pathing 3: <b>Drivetrain</b> → <b>Localizer</b> → <b>Foresight</b>. Each result is applied and saved to the robot right away, so it stays after the robot is turned off.
  <button class="pri sm" id="saveTune" style="margin-left:6px">Save to robot</button></p>
<div class="grid">
  <div class="card">
    <h3>1 · Drivetrain</h3>
    <p class="hint">Hold <b>Spin</b> for each motor. It should turn the wheel so the robot would drive <b>forward</b>.</p>
    <div class="wheelpic" id="wheelPic"></div>
    <div id="dirTests"></div>
    <div class="row"><button class="pri" id="saveDirs">Save directions &amp; reboot</button></div>
  </div>
  <div class="card">
    <h3>2 · Localizer</h3>
    <p class="hint">Motors are released so you can move the robot by hand. Press <b>Start</b>, move it, then <b>Done</b>.</p>
    <div class="steps" id="locSteps"></div>
  </div>
</div>
<div class="card" style="margin-top:14px">
  <h3>3 · Foresight auto-tune</h3>
  <p class="hint">The robot drives itself. Give it room: about 1.5 m in front and to the left. Put it back at the start between steps if needed. Tank robots skip the strafe steps.</p>
  <div class="row"><button class="pri" id="runAll">Run all remaining steps</button><label class="chk"><input type="checkbox" id="pauseBetween" checked> pause between steps</label></div>
  <div class="steps" id="fsSteps"></div>
</div>
</section>

<!-- ======================= TESTS ======================= -->
<section class="tab" id="tab-tests">
<div class="grid">
  <div class="card">
    <h3>Tests</h3>
    <p class="hint">Like Pedro's Tests procedure. The loops run until you press Stop.</p>
    <div class="steps" id="testSteps"></div>
  </div>
  <div class="card">
    <h3>Following</h3>
    <div class="kv"><b>status</b><span id="tStatus">–</span><b>error</b><span id="tErr">–</span><b>target speed</b><span id="tTv">–</span><b>braking</b><span id="tBrk">–</span></div>
    <div class="sub">Speed along the path</div>
    <canvas class="plot" id="plotSpeed"></canvas>
    <div class="sub">Distance from the path (cm)</div>
    <canvas class="plot" id="plotErr"></canvas>
  </div>
</div>
</section>

<!-- ======================= PATHS ======================= -->
<section class="tab" id="tab-path">
<div class="fieldwrap">
  <canvas id="field"></canvas>
  <div class="card">
    <h3>Paths</h3>
    <div class="seg" id="tool" style="margin:8px 0"><button data-v="draw" class="act">Draw</button><button data-v="move">Move point</button><button data-v="goto">Go to</button><button data-v="pan">Pan</button></div>
    <p class="hint" id="toolHint"></p>
    <label class="f">Heading<select id="hMode">
      <option value="tangent">Face where it drives (tangent)</option>
      <option value="reverse">Drive backwards (reverse tangent)</option>
      <option value="constant">Keep one angle</option>
      <option value="linear">Turn smoothly from → to</option>
      <option value="facing">Always face a point</option></select></label>
    <div class="row" id="hArgs"></div>
    <div class="sub">Test paths</div>
    <div class="row"><button class="sm" data-tp="line">Line 1.25 m</button><button class="sm" data-tp="u">U-turn</button><button class="sm" data-tp="s">S-curve</button></div>
    <p class="hint">Puts the robot at 0,0 facing 0° and loads the path. Place the robot on the start mark first.</p>
    <div class="row"><button class="pri" id="runPath">Run path</button><button id="undoPt">Undo</button><button id="clearPts">Clear</button></div>
    <p class="hint" id="runRes">Last run: <b id="rrF">–</b> · max off-path <b id="rrMax">–</b> · robot x <b id="rrX">–</b>, y <b id="rrY">–</b></p>
    <div class="row"><button id="dlRuns">Download runs (0)</button><button id="clearRuns">Clear runs</button></div>
    <p class="hint">Every path run is recorded: the planned path and the robot's position 20 times a second, as a CSV file for plotting. Reloading the page clears them.</p>
    <div class="row"><button id="exportCode">Export code</button><button id="clearTrail">Clear trail</button></div>
    <div class="sub">Position</div>
    <div class="row"><button id="resetPose">Robot is at 0,0 facing 0°</button></div>
    <div class="row"><label class="f">Turn to (°)<input type="number" id="turnDeg" value="90"></label><button id="turnGo" style="align-self:flex-end">Turn</button><button id="holdHere" style="align-self:flex-end">Hold here</button></div>
    <div class="sub">View</div>
    <div class="row"><button class="sm" id="zoomIn">Zoom +</button><button class="sm" id="zoomOut">Zoom −</button><button class="sm" id="center">Center</button></div>
    <p class="hint">Grid: 25 cm squares. x right, y up, angles counter-clockwise.</p>
    <div id="ptList" class="hint"></div>
  </div>
</div>
<div class="card" id="codeCard" style="display:none;margin-top:14px">
  <h3>Code for your sketch</h3>
  <textarea id="codeOut" readonly></textarea>
  <div class="row"><button id="copyCode">Copy</button><button id="closeCode">Close</button></div>
</div>
</section>

<!-- ======================= CONSTANTS ======================= -->
<section class="tab" id="tab-const">
<div class="card">
  <h3>Constants</h3>
  <p class="hint">Everything the tuners found, in meters, seconds and radians (names follow Pedro's ForesightConfig). Edit carefully; changes apply right away.
    <button class="pri sm" id="saveConst">Save to robot</button></p>
  <table class="const" id="constTable"></table>
</div>
</section>

<div id="log"></div>
</main>
<div id="toast"></div>

<script>
"use strict";
const $=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)];
const D2R=Math.PI/180,R2D=180/Math.PI;
let ws=null,cfg=null,board="",imuOk=false,connected=false,tel=null;
const hist=[],trail=[];
const isMec=()=>cfg&&cfg.drive==2;
const esc=s=>String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const css=v=>getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const fmt=(v,n=3)=>(+v).toFixed(n);

// ------------------------------------------------------------------ connection
function wsUrl(){const q=new URLSearchParams(location.search).get("robot");return "ws://"+(q||location.host||"192.168.4.1")+"/ws";}
function connect(){
  try{ws=new WebSocket(wsUrl());}catch(e){setTimeout(connect,2000);return;}
  ws.onopen=()=>{connected=true;setConn();log("connected");};
  ws.onclose=()=>{connected=false;setConn();setTimeout(connect,2000);};
  ws.onerror=()=>{try{ws.close();}catch(e){}};
  ws.onmessage=e=>{let m;try{m=JSON.parse(e.data);}catch(x){return;}onMsg(m);};
}
function send(o){if(ws&&ws.readyState===1)ws.send(JSON.stringify(o));}
function setConn(){const c=$("#conn");c.textContent=connected?"connected":"disconnected";c.className="pill "+(connected?"on":"off");}
function log(s){const l=$("#log");l.insertAdjacentHTML("afterbegin",`<div>${new Date().toLocaleTimeString()}  ${esc(s)}</div>`);while(l.children.length>80)l.lastChild.remove();}
let toastT=0;function toast(s){const t=$("#toast");t.textContent=s;t.classList.add("show");clearTimeout(toastT);toastT=setTimeout(()=>t.classList.remove("show"),3000);}
function setDirty(d){$("#dirty").style.display=d?"":"none";}
// Tuning results and constant edits are saved to the robot right away, so
// they survive a power cycle without pressing Save.
function liveSet(obj){Object.assign(cfg,obj);send({t:"setConfig",cfg:obj,save:true});setDirty(true);fillConst();}
function saveAll(){if(cfg)send({t:"setConfig",cfg,save:true});}

function onMsg(m){
  switch(m.t){
    case "tel":onTel(m);break;
    case "config":cfg=m.cfg;board=m.board||"";imuOk=!!m.imuOk;
      $("#boardInfo").textContent=`Board: ${board} · ${m.platform||""} · Barkhan's Pathing ${m.version}`;
      fillSetup();buildTune();buildTests();fillConst();updateDriveUi();setDirty(false);break;
    case "stepDone":onStepDone(m);break;
    case "log":log(m.msg);break;
    case "saved":if(m.reboot)toast("Saved. The robot is rebooting…");else if(m.saved){toast("Saved to robot");setDirty(false);}else toast("Applied, but NOT saved: press Save to robot");break;
    case "error":toast("Error: "+m.msg);log("error: "+m.msg);if(running){running.el.className="step fail";running=null;}break;
  }
}
// Result of the last path run, for the hardware test sheet: the largest
// distance from the path while following, and where the robot ended up
// (updated for 1.5 s after following stops, while it settles).
let runTrack=null;
function followerName(){return cfg&&cfg.useL1&&!isMec()?`L1 ${(+cfg.l1Distance).toFixed(2)} m`:"Foresight";}
// Every path run is recorded (pose at telemetry rate, 20 Hz) so it can be
// downloaded as CSV and plotted: the planned path against where the robot went.
const recRuns=[];
function trackRun(m){
  if(m.mode==="follow"){
    if(!runTrack||runTrack.done){runTrack={max:0,done:false,f:followerName()};$("#rrF").textContent=runTrack.f+" (running)";$("#rrX").textContent=$("#rrY").textContent="–";
      const segs=activePath||[];
      runTrack.rec={n:recRuns.length+1,f:runTrack.f,t0:m.rt,path:segs.flatMap((sg,k)=>Array.from({length:41},(_,i)=>bez(sg,i/40)).slice(k?1:0)),s:[]};
      recRuns.push(runTrack.rec);if(recRuns.length>50)recRuns.shift();updRec();}
    if(m.te!=null)runTrack.max=Math.max(runTrack.max,Math.abs(m.te));
    $("#rrMax").textContent=(runTrack.max*100).toFixed(1)+" cm";
  }else if(runTrack&&!runTrack.done){runTrack.done=true;runTrack.end=m.rt;$("#rrF").textContent=runTrack.f;}
  if(runTrack&&runTrack.done&&m.rt-runTrack.end<1500){$("#rrX").textContent=fmt(m.x)+" m";$("#rrY").textContent=fmt(m.y)+" m";}
  // keep recording for 1.5 s after the follower finishes, while the robot settles
  if(runTrack&&runTrack.rec&&(!runTrack.done||m.rt-runTrack.end<1500))
    runTrack.rec.s.push([(m.rt-runTrack.rec.t0)/1000,m.x,m.y,m.h,m.te,m.cx,m.cy,m.mode]);
}
function updRec(){const b=$("#dlRuns");if(b)b.textContent=`Download runs (${recRuns.length})`;}
function downloadRuns(){
  if(!recRuns.length){toast("No runs recorded yet");return;}
  const f=v=>v==null?"":(+v).toFixed(4),rows=["run,follower,kind,t_s,x_m,y_m,heading_deg,follower_error_m,closest_x_m,closest_y_m,mode"];
  for(const r of recRuns){
    for(const q of r.path)rows.push(`${r.n},${r.f},path,,${f(q[0])},${f(q[1])},,,,,`);
    for(const q of r.s)rows.push(`${r.n},${r.f},robot,${q[0].toFixed(3)},${f(q[1])},${f(q[2])},${f(q[3])},${f(q[4])},${f(q[5])},${f(q[6])},${q[7]}`);}
  const a=document.createElement("a");a.href=URL.createObjectURL(new Blob([rows.join("\n")+"\n"],{type:"text/csv"}));
  a.download="barkhanpath_runs.csv";document.body.appendChild(a);a.click();setTimeout(()=>{URL.revokeObjectURL(a.href);a.remove();},1000);}
function onTel(m){
  tel=m;m.rt=performance.now();trackRun(m);
  hist.push(m);while(hist.length&&m.rt-hist[0].rt>12000)hist.shift();
  const l=trail[trail.length-1];
  if(!l||Math.hypot(l[0]-m.x,l[1]-m.y)>0.01){trail.push([m.x,m.y]);if(trail.length>4000)trail.shift();}
  $("#poseTxt").textContent=`x ${fmt(m.x)} y ${fmt(m.y)} h ${fmt(m.h,1)}°`;
  const mp=$("#modePill");mp.textContent=m.mode.replace("_"," ")+(m.step?": "+m.step:"");mp.className="pill"+(m.mode==="idle"?"":" on");
  $("#lx").textContent=fmt(m.x)+" m";$("#ly").textContent=fmt(m.y)+" m";$("#lh").textContent=fmt(m.h,1)+"°";
  $("#limu").textContent=cfg&&cfg.imu.type>0?fmt(m.imu,1)+"°":"–";
  $("#lvx").textContent=fmt(m.vx)+" m/s";$("#lvy").textContent=fmt(m.vy)+" m/s";
  for(let i=0;i<3;i++)$("#tk"+i).textContent=m.ticks[i];
  $("#lw").textContent=(m.wheels||[]).map(v=>Math.round(v*100)).join(" / ");
  if(running&&m.step)running.el.querySelector(".res").textContent=m.step;
  $("#tStatus").textContent=m.step||m.mode;$("#tErr").textContent=m.te!=null?fmt(m.te*100,1)+" cm":"–";
  $("#tTv").textContent=m.tv!=null?fmt(m.tv,2)+" m/s":"–";$("#tBrk").textContent=m.brk?"yes":"no";
}

// ------------------------------------------------------------------ tabs, stop
$$("nav button").forEach(b=>b.onclick=()=>{$$("nav button").forEach(x=>x.classList.toggle("act",x===b));$$(".tab").forEach(t=>t.classList.toggle("act",t.id==="tab-"+b.dataset.tab));resizeAll();});
function stopAll(){send({t:"stop"});joyV={x:0,y:0};joyT=0;drawJoys();if(running){running.el.className="step";running=null;}queue=[];}
$("#stopBtn").onclick=stopAll;
document.addEventListener("keydown",e=>{if(/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;if(e.code==="Space"){e.preventDefault();stopAll();}});
function segInit(id,cb){const s=$(id);s.querySelectorAll("button").forEach(b=>b.onclick=()=>{s.querySelectorAll("button").forEach(x=>x.classList.toggle("act",x===b));cb&&cb(b.dataset.v);});}
const segVal=id=>$(id).querySelector("button.act").dataset.v;

// ------------------------------------------------------------------ plots
class Plot{
  constructor(c,series){this.c=c;this.s=series;}
  draw(){
    const c=this.c,ctx=c.getContext("2d"),W=c.width,H=c.height,d=window.devicePixelRatio||1;
    ctx.clearRect(0,0,W,H);if(!hist.length)return;
    const now=hist[hist.length-1].rt,span=10000;let lo=Infinity,hi=-Infinity;
    for(const h of hist)for(const s of this.s){const v=s.get(h);if(v==null)continue;lo=Math.min(lo,v);hi=Math.max(hi,v);}
    if(!isFinite(lo)){lo=-1;hi=1;}if(hi-lo<1e-6){hi+=.5;lo-=.5;}const pad=(hi-lo)*.1;lo-=pad;hi+=pad;
    const L=44*d,R=8*d,T=8*d,B=18*d,X=t=>L+(W-L-R)*(1-(now-t)/span),Y=v=>T+(H-T-B)*(1-(v-lo)/(hi-lo));
    ctx.font=`${10*d}px ui-monospace,monospace`;ctx.fillStyle="#8b98a5";ctx.strokeStyle="#22303c";ctx.lineWidth=1;
    for(let i=0;i<=4;i++){const v=lo+(hi-lo)*i/4,y=Y(v);ctx.beginPath();ctx.moveTo(L,y);ctx.lineTo(W-R,y);ctx.stroke();ctx.fillText(v.toFixed(Math.abs(hi-lo)<3?2:0),2*d,y+3*d);}
    let lx=L+6*d;
    for(const s of this.s){ctx.strokeStyle=s.color;ctx.lineWidth=1.6*d;ctx.setLineDash(s.dash?[5*d,4*d]:[]);ctx.beginPath();let st=false;
      for(const h of hist){const v=s.get(h);if(v==null){st=false;continue;}const x=X(h.rt),y=Y(v);if(x<L)continue;st?ctx.lineTo(x,y):ctx.moveTo(x,y);st=true;}
      ctx.stroke();ctx.setLineDash([]);ctx.fillStyle=s.color;ctx.fillText(s.name,lx,H-5*d);lx+=ctx.measureText(s.name).width+14*d;}
  }
}
const plots={
  drive:new Plot($("#plotDrive"),[{name:"forward m/s",color:css("--l"),get:h=>h.vx},{name:"strafe m/s",color:css("--r"),get:h=>h.vy}]),
  speed:new Plot($("#plotSpeed"),[{name:"target",color:"#8b98a5",dash:1,get:h=>h.tv},{name:"actual",color:css("--acc"),get:h=>h.tv!=null?Math.hypot(h.vx,h.vy):null}]),
  err:new Plot($("#plotErr"),[{name:"error cm",color:css("--warn"),get:h=>h.te!=null?h.te*100:null}])
};
function fitCanvas(c){const r=c.getBoundingClientRect(),d=window.devicePixelRatio||1,w=Math.round(r.width*d),h=Math.round(r.height*d);if(w>0&&(c.width!==w||c.height!==h)){c.width=w;c.height=h;}}
function resizeAll(){Object.values(plots).forEach(p=>fitCanvas(p.c));fitCanvas($("#field"));}
window.addEventListener("resize",resizeAll);

// ------------------------------------------------------------------ drive
let joyV={x:0,y:0},joyT=0,active=0;const keys=new Set();
$("#speed").oninput=e=>$("#speedTxt").textContent=Math.round(e.target.value*100)+"%";
function updateDriveUi(){
  const m=isMec();$("#turnWrap").style.display=m?"":"none";
  $("#driveHint").textContent=m?"Left stick moves, the bar turns. Keys: W A S D move, Q E turn.":"Drag the stick (up = forward, sideways = turn), or use W A S D.";
  const names=!cfg?["enc 1","enc 2","enc 3"]:cfg.locType==0?["left enc","right enc","–"]:cfg.locType==1?["fwd pod","strafe pod","–"]:["left pod","right pod","strafe pod"];
  names.forEach((n,i)=>$("#tk"+i+"n").textContent=n);
}
function drawJoy(c,vx,vy,xOnly){const g=c.getContext("2d"),W=c.width,H=c.height;g.clearRect(0,0,W,H);g.fillStyle="#0b0f13";g.strokeStyle="#2a3440";g.lineWidth=2;
  g.beginPath();if(xOnly)g.roundRect(1,1,W-2,H-2,H/2);else g.arc(W/2,H/2,W/2-2,0,7);g.fill();g.stroke();
  const kx=W/2+vx*(W/2-30),ky=H/2-(xOnly?0:vy*(H/2-30));g.fillStyle=(vx||vy)?css("--acc"):"#2a3440";g.beginPath();g.arc(kx,ky,xOnly?24:28,0,7);g.fill();}
function drawJoys(){drawJoy($("#joy"),joyV.x,joyV.y,false);drawJoy($("#joyT"),joyT,0,true);}
function bindJoy(c,xOnly,set){let on=false;
  const pos=e=>{const b=c.getBoundingClientRect();let x=(e.clientX-b.left)/b.width*2-1,y=xOnly?0:-((e.clientY-b.top)/b.height*2-1);const n=Math.hypot(x,y);if(n>1){x/=n;y/=n;}set(x,y);drawJoys();};
  c.addEventListener("pointerdown",e=>{on=true;active++;c.setPointerCapture(e.pointerId);pos(e);});
  c.addEventListener("pointermove",e=>{if(on)pos(e);});
  const up=()=>{if(!on)return;on=false;active--;set(0,0);drawJoys();if(!active&&!keys.size)send({t:"stop"});};
  c.addEventListener("pointerup",up);c.addEventListener("pointercancel",up);}
bindJoy($("#joy"),false,(x,y)=>joyV={x,y});bindJoy($("#joyT"),true,x=>joyT=x);
const KM={KeyW:[0,1,0],ArrowUp:[0,1,0],KeyS:[0,-1,0],ArrowDown:[0,-1,0],KeyA:[-1,0,0],ArrowLeft:[-1,0,0],KeyD:[1,0,0],ArrowRight:[1,0,0],KeyQ:[0,0,-1],KeyE:[0,0,1]};
document.addEventListener("keydown",e=>{if(!$("#tab-drive").classList.contains("act")||/INPUT|SELECT/.test(e.target.tagName))return;if(KM[e.code]){e.preventDefault();keys.add(e.code);}});
document.addEventListener("keyup",e=>{if(KM[e.code]){keys.delete(e.code);if(!keys.size&&!active){joyV={x:0,y:0};joyT=0;send({t:"stop"});}drawJoys();}});
setInterval(()=>{
  if(keys.size){let x=0,y=0,t=0;keys.forEach(k=>{x+=KM[k][0];y+=KM[k][1];t+=KM[k][2];});joyV={x:Math.max(-1,Math.min(1,x)),y:Math.max(-1,Math.min(1,y))};joyT=Math.max(-1,Math.min(1,t));drawJoys();}
  if(!active&&!keys.size)return;
  const sp=+$("#speed").value;
  if(isMec())send({t:"manual",f:joyV.y*sp,s:-joyV.x*sp,r:-joyT*sp});
  else send({t:"manual",f:joyV.y*sp,s:0,r:-joyV.x*sp*0.8});
},50);
$("#resetPose1").onclick=()=>{send({t:"setPose",x:0,y:0,h:0});trail.length=0;};

// ------------------------------------------------------------------ setup
const DRV=[{n:"PWM + DIR",ex:"Cytron MD10C, DRV8871",p:[["pwm","PWM"],["a","DIR"]]},
           {n:"EN + IN1 + IN2",ex:"TB6612FNG, L298N, L293D",p:[["pwm","EN"],["a","IN1"],["b","IN2"]]},
           {n:"Two PWM pins",ex:"DRV8833, BTS7960, MX1508",p:[["a","IN1"],["b","IN2"]]}];
const motorNames=()=>isMec()?["Front left","Front right","Back left","Back right"]:["Left","Right","Left rear","Right rear"];
const nMotors=()=>cfg.drive==0?2:4;
const encNames=()=>cfg.locType==0?["Left wheel encoder","Right wheel encoder"]:cfg.locType==1?["Forward pod","Strafe pod"]:["Left pod","Right pod","Strafe pod"];
function fillSetup(){
  if(!cfg)return;
  $("#drive").value=cfg.drive;$("#pwmFreq").value=cfg.pwmFreq;$("#slowDecay").checked=cfg.slowDecay;
  $("#locType").value=cfg.locType;$("#imuType").value=cfg.imu.type;$("#imuSda").value=cfg.imu.sda;$("#imuScl").value=cfg.imu.scl;
  $("#imuState").innerHTML=cfg.imu.type==0?"":imuOk?'<span class="ok">IMU working</span>':'<span class="bad">IMU not found: check wiring and pins, then reboot</span>';
  const w=cfg.wifi;$("#wifiMode").value=w.mode;$("#apSsid").value=w.apSsid;$("#apPass").value=w.apPass;$("#ssid").value=w.ssid;$("#pass").value=w.pass;$("#host").value=w.host;
  renderMotors();renderEnc();checkPins();
}
function renderMotors(){
  const box=$("#motorCfg");box.innerHTML="";const names=motorNames();
  for(let i=0;i<nMotors();i++){const m=cfg.motors[i],t=DRV[m.drv],d=document.createElement("div");d.className="box";
    d.innerHTML=`<div class="row"><span class="name">${names[i]}</span><div class="spacer"></div><label class="chk"><input type="checkbox" data-m="inv"${m.inv?" checked":""}> Reversed</label></div>
      <label class="f">Driver<select data-m="drv">${DRV.map((x,j)=>`<option value="${j}"${j==m.drv?" selected":""}>${x.n} — ${x.ex}</option>`).join("")}</select></label>
      <div class="row">${t.p.map(([k,l])=>`<label class="f">${l} pin<input type="number" data-m="${k}" value="${m[k]}"></label>`).join("")}</div>`;
    d.querySelectorAll("[data-m]").forEach(inp=>inp.onchange=()=>{const k=inp.dataset.m;m[k]=inp.type==="checkbox"?inp.checked:+inp.value;if(k==="drv")renderMotors();checkPins();});
    box.appendChild(d);}
}
function renderEnc(){
  const box=$("#encCfg");box.innerHTML="";const names=encNames();
  names.forEach((nm,i)=>{const e=cfg.enc[i],d=document.createElement("div");d.className="box";
    d.innerHTML=`<span class="name">${nm}</span><div class="row"><label class="f">Pin A<input type="number" data-e="a" value="${e.a}"></label><label class="f">Pin B (-1: none)<input type="number" data-e="b" value="${e.b}"></label></div>`;
    d.querySelectorAll("[data-e]").forEach(inp=>inp.onchange=()=>{e[inp.dataset.e]=+inp.value;checkPins();});box.appendChild(d);});
}
$("#drive").onchange=()=>{cfg.drive=+$("#drive").value;if(cfg.drive==2&&cfg.locType==0)cfg.locType=1;$("#locType").value=cfg.locType;renderMotors();renderEnc();checkPins();};
$("#locType").onchange=()=>{cfg.locType=+$("#locType").value;renderEnc();checkPins();};
function pinRules(){const b=board.toUpperCase();
  if(b.includes("S3"))return{bad:[22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37],warn:{0:"boot pin",3:"strapping pin",45:"strapping pin",46:"strapping pin",19:"USB",20:"USB",43:"Serial TX",44:"Serial RX"},inOnly:[],max:48};
  if(b.includes("C3"))return{bad:[11,12,13,14,15,16,17],warn:{2:"strapping pin",8:"strapping pin",9:"boot pin",18:"USB",19:"USB",20:"Serial RX",21:"Serial TX"},inOnly:[],max:21};
  if(b.includes("S2")||b.includes("C6")||b.includes("H2")||b.includes("P4")||b.includes("SIM"))return{bad:[],warn:{},inOnly:[],max:60};
  return{bad:[6,7,8,9,10,11],warn:{0:"boot pin",2:"strapping pin",12:"strapping pin",15:"strapping pin",1:"Serial TX",3:"Serial RX",5:"strapping pin"},inOnly:[34,35,36,37,38,39],max:39};}
function checkPins(){
  if(!cfg)return true;const R=pinRules(),used={},errs=[],warns=[],names=motorNames();
  const add=(p,what,out)=>{if(p==null||p<0)return;(used[p]=used[p]||[]).push(what);
    if(p>R.max||R.bad.includes(p))errs.push(`pin ${p} (${what}) can't be used on this board`);
    else if(out&&R.inOnly.includes(p))errs.push(`pin ${p} (${what}) is input-only`);
    else if(!out&&R.inOnly.includes(p))warns.push(`pin ${p} (${what}) has no pull-up`);
    if(R.warn[p])warns.push(`pin ${p} (${what}) is a ${R.warn[p]}`);};
  for(let i=0;i<nMotors();i++){const m=cfg.motors[i];DRV[m.drv].p.forEach(([k,l])=>{if(m[k]<0)errs.push(`${names[i]}: ${l} not set`);add(m[k],`${names[i]} ${l}`,true);});}
  encNames().forEach((n,i)=>{const e=cfg.enc[i];if(e.a<0)errs.push(`${n}: pin A not set`);add(e.a,n+" A",false);add(e.b,n+" B",false);});
  if(cfg.imu.type>0){add(cfg.imu.sda,"IMU SDA",true);add(cfg.imu.scl,"IMU SCL",true);}
  if((cfg.locType==1||cfg.locType==3)&&cfg.imu.type==0)errs.push("this localizer needs an IMU");
  if(isMec()&&cfg.locType==0)errs.push("mecanum needs odometry pods (wheels slip sideways)");
  for(const p in used)if(used[p].length>1)errs.push(`pin ${p} used twice: ${used[p].join(", ")}`);
  $("#pinSummary").innerHTML=errs.length?`<span class="bad">✗ ${errs.map(esc).join(" · ")}</span>`:warns.length?`<span class="warn">⚠ ${warns.map(esc).join(" · ")}</span>`:`<span class="ok">✓ pins look good</span>`;
  return !errs.length;
}
$("#saveHw").onclick=()=>{
  if(!cfg)return;if(!checkPins()&&!confirm("Some settings look wrong. Save anyway?"))return;
  cfg.drive=+$("#drive").value;cfg.pwmFreq=+$("#pwmFreq").value;cfg.slowDecay=$("#slowDecay").checked;cfg.locType=+$("#locType").value;
  cfg.imu={type:+$("#imuType").value,sda:+$("#imuSda").value,scl:+$("#imuScl").value};
  const w=cfg.wifi;w.mode=+$("#wifiMode").value;w.apSsid=$("#apSsid").value;w.apPass=$("#apPass").value;w.ssid=$("#ssid").value;w.pass=$("#pass").value;w.host=$("#host").value||"barkhanpath";
  if(w.apPass&&w.apPass.length<8){toast("Robot network password needs 8+ characters");return;}
  send({t:"setConfig",cfg,save:true});};
$("#factory").onclick=()=>{if(confirm("Reset ALL settings to defaults and reboot?"))send({t:"resetConfig"});};

// ------------------------------------------------------------------ steps engine
let running=null,queue=[];
function stepEl(container,id,num,title,hint,inputs,onStart,opts={}){
  const el=document.createElement("div");el.className="step"+(opts.skip?" skip":"");el.id="st-"+id;
  el.innerHTML=`<div class="n">${num}</div><div><h4>${title}</h4><div class="hint" style="margin:2px 0 0">${hint}</div>
    <div class="ins">${(inputs||[]).map(i=>`<label class="f">${i.label}<input type="number" step="any" data-k="${i.k}" value="${i.v}"></label>`).join("")}</div><div class="res"></div></div>
    <div style="display:flex;flex-direction:column;gap:6px">${opts.skip?'<span class="hint">n/a</span>':`<button class="pri sm" data-a="go">${opts.manual?"Start":"Run"}</button>${opts.manual?'<button class="sm" data-a="done">Done</button>':""}`}</div>`;
  if(!opts.skip){el.querySelector('[data-a="go"]').onclick=()=>onStart(el,vals(el));
    const dn=el.querySelector('[data-a="done"]');if(dn)dn.onclick=()=>send({t:"stepStop"});}
  container.appendChild(el);return el;
}
const vals=el=>{const o={};el.querySelectorAll("[data-k]").forEach(i=>o[i.dataset.k]=+i.value);return o;};
function runStep(el,name,params,apply,onDone){
  if(running){toast("Another step is running");return;}
  running={el,name,apply,onDone};el.className="step run";el.querySelector(".res").textContent="starting…";
  send({t:"step",name,params:params||{}});
}
function onStepDone(m){
  const r=running;if(!r||r.name!==m.step){log(`${m.step}: ${m.ok?"done":m.msg}`);return;}
  running=null;
  const v=m.values||{},vs=Object.entries(v).map(([k,x])=>`${k} = ${+x.toFixed(4)}`).join("   ");
  r.el.className="step "+(m.ok?"done":"fail");
  r.el.querySelector(".res").innerHTML=(m.ok?"":'<span class="bad">'+esc(m.msg)+"</span> ")+esc(vs)+(m.ok&&m.msg?" "+esc(m.msg):"");
  if(m.ok&&r.apply){const a=r.apply(v);if(a&&Object.keys(a).length)liveSet(a);}
  log(`${m.step}: ${m.ok?"done":"failed: "+m.msg}`);
  if(r.onDone)r.onDone(m);
  if(!m.ok)queue=[];
  if(queue.length){if($("#pauseBetween").checked){toast("Step done. Put the robot back, then press Run all again.");queue=[];}else{const n=queue.shift();setTimeout(n,1500);}}
}

// Track width check: turn the two tape offsets into the real angle and correct trackWidth.
// The robot spun left, so a mark left of the tape at the front means it turned too far.
function twForm(el,v){
  const res=el.querySelector(".res"),f=document.createElement("div");f.className="ins";
  const side=k=>`<select data-s="${k}"><option value="1">left of the tape</option><option value="-1">right of the tape</option></select>`;
  f.innerHTML=`<label class="f">front mark off by (cm)<input type="number" step="any" data-m="f" value="0"></label>${side("f")}
    <label class="f">back mark off by (cm)<input type="number" step="any" data-m="b" value="0"></label>${side("b")}
    <label class="f">front to back mark (cm)<input type="number" step="any" data-m="d" value="20"></label>
    <button class="pri sm">Apply</button><div class="hint" data-o></div>`;
  res.appendChild(f);
  const num=k=>+f.querySelector(`[data-m="${k}"]`).value,sg=k=>+f.querySelector(`[data-s="${k}"]`).value;
  f.querySelector("button").onclick=()=>{
    const d=num("d"),out=f.querySelector("[data-o]");
    if(!(d>0)){out.innerHTML='<span class="bad">Enter the distance between the marks</span>';return;}
    const e=Math.atan2(num("f")*sg("f")-num("b")*sg("b"),d)*180/Math.PI,real=360*v.turns+e;
    const tw=cfg.trackWidth,nw=tw*v.odoDeg/real,pct=100*(v.odoDeg-real)/real;
    if(!(nw>0.02&&nw<2)){out.innerHTML='<span class="bad">That gives an impossible track width: check the measurements</span>';return;}
    out.textContent=`Real ${real.toFixed(1)}°, odometry ${v.odoDeg.toFixed(1)}° (${pct>=0?"+":""}${pct.toFixed(2)}%). Track width ${tw.toFixed(4)} → ${nw.toFixed(4)} m, saved.`;
    liveSet({trackWidth:+nw.toFixed(5)});};
}

// ------------------------------------------------------------------ tune page
function buildTune(){
  // drivetrain directions
  const pic=$("#wheelPic"),names=motorNames(),n=nMotors();
  pic.innerHTML=(n==2?[0,1]:[0,1,2,3]).map(i=>`<div id="wp${i}">${names[i]}</div>`).join("");
  const box=$("#dirTests");box.innerHTML="";
  for(let i=0;i<n;i++){const d=document.createElement("div");d.className="row";
    d.innerHTML=`<span style="width:90px">${names[i]}</span><button class="sm">Spin</button><select style="max-width:170px"><option value="">it turned…</option><option value="f">forward</option><option value="r">backward</option></select>`;
    const b=d.querySelector("button"),sel=d.querySelector("select");let iv=null;
    const go=e=>{e.preventDefault();$("#wp"+i).classList.add("hl");send({t:"motorTest",i,p:0.5});iv=setInterval(()=>send({t:"motorTest",i,p:0.5}),100);};
    const end=()=>{$("#wp"+i).classList.remove("hl");if(iv){clearInterval(iv);iv=null;send({t:"stop"});}};
    b.addEventListener("pointerdown",go);["pointerup","pointerleave","pointercancel"].forEach(ev=>b.addEventListener(ev,end));
    sel.onchange=()=>{if(sel.value==="r"){cfg.motors[i].inv=!cfg.motors[i].inv;toast(`${names[i]} will be reversed after saving`);}};
    box.appendChild(d);}
  // localizer
  const L=$("#locSteps");L.innerHTML="";const lt=cfg.locType,hasImu=cfg.imu.type>0&&lt!=2;
  const tpmApply=v=>{const o={};["tpm0","tpm1","tpm2"].forEach(k=>{if(v[k]!=null)o[k]=v[k];});return o;};
  stepEl(L,"locF",1,"Push forward","Push the robot straight forward exactly this far (use a tape measure).",[{label:"distance (m)",k:"distance",v:1.0}],
    (el,p)=>runStep(el,"locForward",p,tpmApply),{manual:1});
  stepEl(L,"locS",2,"Push left","Push the robot straight to the left exactly this far.",[{label:"distance (m)",k:"distance",v:1.0}],
    (el,p)=>runStep(el,"locStrafe",p,tpmApply),{manual:1,skip:lt==0});
  stepEl(L,"locR",3,"Spin counter-clockwise",hasImu?"Turn the robot in place, counter-clockwise, at least half a turn. The IMU measures the angle.":"Turn the robot in place exactly this many degrees, counter-clockwise (line it up with a mark).",
    hasImu?[]:[{label:"degrees",k:"degrees",v:180}],
    (el,p)=>runStep(el,"locSpin",p,v=>{const o={};for(const k in v){if(k==="imuInverted"){liveSetFlag(v[k]>0.5);}else o[k]=v[k];}return o;}),{manual:1});
  stepEl(L,"locTw",4,"Track width check","Before: stick a long strip of tape on the floor and put the robot on it so the tape runs under its front and back marks (or front and back edge centres). The robot spins left by itself and stops near where it started; then measure how far each mark is off the tape.",
    [{label:"turns",k:"turns",v:5},{label:"power (%)",k:"power",v:40}],
    (el,p)=>runStep(el,"locSpinCheck",p,null,m=>{if(m.ok)twForm(el,m.values);}),{skip:lt!=0||hasImu});
  stepEl(L,"locOdo",5,"Odometry test","The robot drives forward, left and turns for a second each, then checks x, y and heading went the right way. If it barely moves, raise the power.",[{label:"power (%)",k:"power",v:60}],
    (el,p)=>runStep(el,"testOdometry",p));
  // foresight
  const F=$("#fsSteps");F.innerHTML="";const mec=isMec(),fs=cfg;
  const S=[
    ["fwdVelocity","Max forward velocity","Full power forward for the distance; records the top speed.",[{label:"distance (m)",k:"distance",v:1.2}],v=>({maxFwdVel:v.velocity}),0],
    ["strafeVelocity","Max strafe velocity","Full power to the left.",[{label:"distance (m)",k:"distance",v:1.2}],v=>({maxStrafeVel:v.velocity}),1],
    ["fwdDecel","Forward deceleration","Speeds up, then coasts to a stop with no power.",[{label:"velocity (m/s)",k:"velocity",v:+(0.6*fs.maxFwdVel).toFixed(2)}],v=>({natFwdDecel:v.decel}),0],
    ["strafeDecel","Strafe deceleration","The same, sideways.",[{label:"velocity (m/s)",k:"velocity",v:+(0.6*fs.maxStrafeVel).toFixed(2)}],v=>({natStrafeDecel:v.decel}),1],
    ["headingBraking","Heading braking","Spins back and forth at 12 speeds and brakes each time.",[],v=>({headBrakeLin:v.linear,headBrakeQuad:v.quadratic}),0],
    ["headingTuner","Heading tuner","Spins in one direction for about a second (system identification).",[],v=>({headingP:v.kP}),0],
    ["fwdBraking","Forward braking","Drives forward and back at 5 speeds, braking each time.",[{label:"distance (m)",k:"distance",v:0.9}],v=>({linBrakeFwd:v.linear,quadBrakeFwd:v.quadratic}),0],
    ["strafeBraking","Strafe braking","The same, sideways.",[{label:"distance (m)",k:"distance",v:0.9}],v=>({linBrakeStrafe:v.linear,quadBrakeStrafe:v.quadratic}),1],
    ["fwdTranslational","Forward translational","Drives forward 20–60 cm to measure its response.",[],v=>({fwdTransPrimary:v.primary,fwdTransSecondary:v.secondary,coastKV:v.coastKV,brakeKV:v.brakeKV}),0],
    ["strafeTranslational","Strafe translational","The same, to the left.",[],v=>({strafeTransPrimary:v.primary,strafeTransSecondary:v.secondary}),1],
  ];
  fsRunners=[];
  S.forEach(([name,title,hint,inputs,apply,strafe],i)=>{
    const skip=strafe&&!mec;
    const el=stepEl(F,name,i+1,title,hint,inputs,(el,p)=>{
      if(name==="fwdBraking"||name==="strafeBraking")Object.assign(p,{headLin:cfg.headBrakeLin,headQuad:cfg.headBrakeQuad,headKP:cfg.headingP});
      runStep(el,name,p,apply,()=>{const d=$("#st-fwdDecel"),sd=$("#st-strafeDecel");
        if(name==="fwdVelocity"&&d)d.querySelector('[data-k="velocity"]').value=(0.6*cfg.maxFwdVel).toFixed(2);
        if(name==="strafeVelocity"&&sd)sd.querySelector('[data-k="velocity"]').value=(0.6*cfg.maxStrafeVel).toFixed(2);});
    },{skip});
    if(!skip)fsRunners.push(el);
  });
}
let fsRunners=[];
function liveSetFlag(inv){cfg.imuInverted=inv;send({t:"setConfig",cfg:{imuInverted:inv},save:true});setDirty(true);if(inv)toast("IMU direction flipped");}
$("#runAll").onclick=()=>{
  const todo=fsRunners.filter(el=>!el.classList.contains("done"));if(!todo.length){toast("All steps are done");return;}
  queue=todo.slice(1).map(el=>()=>el.querySelector('[data-a="go"]').click());todo[0].querySelector('[data-a="go"]').click();
};
$("#saveTune").onclick=saveAll;$("#saveConst").onclick=saveAll;
$("#saveDirs").onclick=()=>{if(cfg)send({t:"setConfig",cfg:{motors:cfg.motors},save:true});};

// ------------------------------------------------------------------ tests page
function buildTests(){
  const T=$("#testSteps");T.innerHTML="";const mec=isMec();
  const loop=(id,name,title,hint,inputs,skip)=>stepEl(T,id,"▶",title,hint,inputs,(el,p)=>{trail.length=0;runStep(el,name,p);},{manual:1,skip});
  loop("tOdo","testOdometry","Odometry","Drives forward, left and turns for 1 s each, then checks the readings.",[{label:"power (%)",k:"power",v:60}],false).querySelector('[data-a="done"]').remove();
  loop("tLine","testLine","Line","Drives forward and back along a line.",[{label:"distance (m)",k:"distance",v:1.0}],false);
  loop("tCurve","testCurve","Curve","A quarter-circle forward and back"+(mec?", facing the direction of travel.":" (backwards on the way back)."),[{label:"size (m)",k:"distance",v:0.8}],false);
  loop("tInt","testInterp","Interpolation","The curve again: first facing 180°, then tangent, then 0°.",[{label:"size (m)",k:"distance",v:0.8}],!mec);
  loop("tHold","testHold","Hold","Holds its position. Push it and watch it come back.",[],false);
}

// ------------------------------------------------------------------ field / paths
const field=$("#field");
let view={cx:0.6,cy:0.3,scale:160},waypoints=[],activePath=null,gotoTarget=null,lastRun=null,dragIdx=-1;
const hints={draw:"Click to add waypoints. The path starts at the robot and leaves the way it faces.",move:"Drag a waypoint to move it.",goto:"Click where the robot should drive in a straight line.",pan:"Drag to move the view; the mouse wheel zooms."};
segInit("#tool",v=>$("#toolHint").textContent=hints[v]);$("#toolHint").textContent=hints.draw;
function renderHArgs(){const m=$("#hMode").value,a=$("#hArgs");
  a.innerHTML=m==="constant"?'<label class="f">angle (°)<input type="number" id="hA" value="0"></label>':m==="linear"?'<label class="f">from (°)<input type="number" id="hA" value="0"></label><label class="f">to (°)<input type="number" id="hB" value="90"></label>':m==="facing"?'<label class="f">x (m)<input type="number" id="hX" value="1"></label><label class="f">y (m)<input type="number" id="hY" value="0"></label>':"";}
$("#hMode").onchange=renderHArgs;
function headingSpec(){const m=$("#hMode").value,g=id=>{const e=$(id);return e?+e.value:0;};
  if(!isMec()&&m!=="reverse")return{mode:"tangent"};
  return{mode:m,a:g("#hA"),b:g("#hB"),x:g("#hX"),y:g("#hY")};}
function w2s(x,y){const d=window.devicePixelRatio||1;return[field.width/2+(x-view.cx)*view.scale*d,field.height/2-(y-view.cy)*view.scale*d];}
function s2w(px,py){const d=window.devicePixelRatio||1;return[view.cx+(px*d-field.width/2)/(view.scale*d),view.cy-(py*d-field.height/2)/(view.scale*d)];}
const rpose=()=>tel?{x:tel.x,y:tel.y,h:tel.h*D2R}:{x:0,y:0,h:0};
function buildSegs(){
  if(!waypoints.length)return[];
  const p=rpose(),rev=$("#hMode").value==="reverse",P=[[p.x,p.y],...waypoints],n=P.length,T=[];
  for(let i=0;i<n;i++){
    if(i===0){const L=Math.hypot(P[1][0]-P[0][0],P[1][1]-P[0][1]);let dir=p.h+(rev?Math.PI:0);
      if(isMec()&&$("#hMode").value!=="tangent")dir=Math.atan2(P[1][1]-P[0][1],P[1][0]-P[0][0]);T.push([Math.cos(dir)*L,Math.sin(dir)*L]);}
    else if(i===n-1)T.push([P[i][0]-P[i-1][0],P[i][1]-P[i-1][1]]);
    else T.push([(P[i+1][0]-P[i-1][0])/2,(P[i+1][1]-P[i-1][1])/2]);}
  const segs=[];for(let i=0;i<n-1;i++){const a=P[i],b=P[i+1];
    segs.push([[a[0],a[1]],[a[0]+T[i][0]/3,a[1]+T[i][1]/3],[b[0]-T[i+1][0]/3,b[1]-T[i+1][1]/3],[b[0],b[1]]].map(q=>q.map(v=>+v.toFixed(4))));}
  return segs;
}
function bez(P,t){let Q=P.map(p=>p.slice());for(let k=1;k<Q.length;k++)for(let i=0;i<Q.length-k;i++)Q[i]=[Q[i][0]*(1-t)+Q[i+1][0]*t,Q[i][1]*(1-t)+Q[i+1][1]*t];return Q[0];}
function drawSegs(ctx,segs,color,w,dash){ctx.strokeStyle=color;ctx.lineWidth=w;ctx.setLineDash(dash||[]);ctx.beginPath();
  segs.forEach((s,k)=>{for(let i=0;i<=40;i++){const[x,y]=bez(s,i/40),[a,b]=w2s(x,y);(k===0&&i===0)?ctx.moveTo(a,b):ctx.lineTo(a,b);}});ctx.stroke();ctx.setLineDash([]);}
function drawRobot(ctx,p,d){
  const mec=isMec(),tw=mec?0.3:0.22,len=mec?0.3:0.26,s=view.scale*d,[rx,ry]=w2s(p.x,p.y);
  ctx.save();ctx.translate(rx,ry);ctx.rotate(-p.h);
  ctx.fillStyle="rgba(63,182,255,.18)";ctx.strokeStyle=css("--acc");ctx.lineWidth=2*d;ctx.beginPath();ctx.rect(-len/2*s,-tw/2*s,len*s,tw*s);ctx.fill();ctx.stroke();
  ctx.fillStyle="#cfd8e0";const ww=len*0.3*s,wh=5*d;
  if(mec)[[-1,-1],[-1,1],[1,-1],[1,1]].forEach(([a,b])=>ctx.fillRect(a*len*0.3*s-ww/2,b*tw/2*s-wh/2,ww,wh));
  else[-1,1].forEach(b=>ctx.fillRect(-len*0.35*s,b*tw/2*s-wh/2,len*0.7*s,wh));
  ctx.beginPath();ctx.moveTo(len/2*s+10*d,0);ctx.lineTo(len/2*s-4*d,-7*d);ctx.lineTo(len/2*s-4*d,7*d);ctx.closePath();ctx.fillStyle=css("--acc");ctx.fill();ctx.restore();}
function drawField(){
  const ctx=field.getContext("2d"),W=field.width,H=field.height,d=window.devicePixelRatio||1;ctx.clearRect(0,0,W,H);
  const[x0,y1]=s2w(0,0),[x1,y0]=s2w(W/d,H/d);ctx.font=`${10*d}px ui-monospace,monospace`;
  for(let g=Math.floor(x0/.25)*.25;g<=x1;g+=.25){const M=Math.abs(g-Math.round(g))<1e-6,[a]=w2s(g,0);ctx.strokeStyle=M?"#26323e":"#161e26";ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(a,0);ctx.lineTo(a,H);ctx.stroke();if(M){ctx.fillStyle="#56636f";ctx.fillText(Math.round(g)+"m",a+3*d,H-5*d);}}
  for(let g=Math.floor(y0/.25)*.25;g<=y1;g+=.25){const M=Math.abs(g-Math.round(g))<1e-6,[,b]=w2s(0,g);ctx.strokeStyle=M?"#26323e":"#161e26";ctx.beginPath();ctx.moveTo(0,b);ctx.lineTo(W,b);ctx.stroke();if(M&&Math.round(g)){ctx.fillStyle="#56636f";ctx.fillText(Math.round(g)+"m",3*d,b-3*d);}}
  if(trail.length>1){ctx.strokeStyle="rgba(62,207,142,.7)";ctx.lineWidth=2*d;ctx.beginPath();trail.forEach((p,i)=>{const[a,b]=w2s(p[0],p[1]);i?ctx.lineTo(a,b):ctx.moveTo(a,b);});ctx.stroke();}
  if(activePath)drawSegs(ctx,activePath,"rgba(63,182,255,.45)",4*d);
  const segs=buildSegs();if(segs.length)drawSegs(ctx,segs,css("--acc"),2*d,[6*d,5*d]);
  waypoints.forEach((p,i)=>{const[a,b]=w2s(p[0],p[1]);ctx.fillStyle=css("--acc");ctx.beginPath();ctx.arc(a,b,6*d,0,7);ctx.fill();ctx.fillStyle="#cfd8e0";ctx.font=`${11*d}px system-ui`;ctx.fillText(i+1,a+8*d,b-8*d);});
  if($("#hMode").value==="facing"&&$("#hX")){const[a,b]=w2s(+$("#hX").value,+$("#hY").value);ctx.strokeStyle=css("--warn");ctx.lineWidth=2*d;ctx.beginPath();ctx.arc(a,b,7*d,0,7);ctx.stroke();}
  if(gotoTarget){const[a,b]=w2s(...gotoTarget);ctx.strokeStyle=css("--warn");ctx.lineWidth=2*d;ctx.beginPath();ctx.moveTo(a-10*d,b);ctx.lineTo(a+10*d,b);ctx.moveTo(a,b-10*d);ctx.lineTo(a,b+10*d);ctx.stroke();}
  if(tel&&tel.cx!=null){const[a,b]=w2s(tel.cx,tel.cy);ctx.fillStyle=css("--warn");ctx.beginPath();ctx.arc(a,b,4*d,0,7);ctx.fill();}
  drawRobot(ctx,rpose(),d);
  $("#ptList").textContent=waypoints.length?"Waypoints: "+waypoints.map((p,i)=>`${i+1}:(${p[0].toFixed(2)}, ${p[1].toFixed(2)})`).join("  "):"";
}
let pan=null;
field.addEventListener("pointerdown",e=>{const b=field.getBoundingClientRect(),px=e.clientX-b.left,py=e.clientY-b.top,tool=segVal("#tool");
  if(tool==="pan"){pan={px,py,cx:view.cx,cy:view.cy};field.setPointerCapture(e.pointerId);return;}
  const[x,y]=s2w(px,py).map(v=>+v.toFixed(3));
  if(tool==="draw")waypoints.push([x,y]);
  else if(tool==="move"){let best=-1,bd=0.08;waypoints.forEach((p,i)=>{const dd=Math.hypot(p[0]-x,p[1]-y);if(dd<bd){bd=dd;best=i;}});dragIdx=best;if(best>=0)field.setPointerCapture(e.pointerId);}
  else if(tool==="goto"){gotoTarget=[x,y];trail.length=0;send({t:"goto",x,y,rev:$("#hMode").value==="reverse"});}});
field.addEventListener("pointermove",e=>{const b=field.getBoundingClientRect(),px=e.clientX-b.left,py=e.clientY-b.top;
  if(pan){view.cx=pan.cx-(px-pan.px)/view.scale;view.cy=pan.cy+(py-pan.py)/view.scale;}
  if(dragIdx>=0)waypoints[dragIdx]=s2w(px,py).map(v=>+v.toFixed(3));});
field.addEventListener("pointerup",()=>{pan=null;dragIdx=-1;});
field.addEventListener("wheel",e=>{e.preventDefault();view.scale=Math.max(30,Math.min(1200,view.scale*(e.deltaY<0?1.15:1/1.15)));},{passive:false});
$("#zoomIn").onclick=()=>view.scale=Math.min(1200,view.scale*1.25);$("#zoomOut").onclick=()=>view.scale=Math.max(30,view.scale/1.25);
$("#center").onclick=()=>{const p=rpose();view.cx=p.x;view.cy=p.y;};
const testPaths={line:[[1.25,0]],u:[[1.0,0.5],[0,1.0]],s:[[0.75,0.25],[1.5,0.5]]};
document.querySelectorAll("[data-tp]").forEach(b=>b.onclick=()=>{
  send({t:"stop"});send({t:"setPose",x:0,y:0,h:0});trail.length=0;gotoTarget=null;activePath=null;$("#hMode").value="tangent";$("#hMode").onchange&&$("#hMode").onchange();
  if(tel){tel.x=0;tel.y=0;tel.h=0;}
  waypoints=testPaths[b.dataset.tp].map(q=>q.slice());toast(b.textContent+" loaded. Press Run path.");});
$("#undoPt").onclick=()=>waypoints.pop();$("#clearPts").onclick=()=>{waypoints=[];gotoTarget=null;};
$("#clearTrail").onclick=()=>trail.length=0;
$("#dlRuns").onclick=downloadRuns;$("#clearRuns").onclick=()=>{recRuns.length=0;updRec();toast("Runs cleared");};
$("#resetPose").onclick=()=>{send({t:"setPose",x:0,y:0,h:0});trail.length=0;};
$("#turnGo").onclick=()=>send({t:"turn",h:+$("#turnDeg").value});
$("#holdHere").onclick=()=>send({t:"hold"});
$("#runPath").onclick=()=>{const segs=buildSegs();if(!segs.length){toast("Add waypoints first");return;}
  const heading=headingSpec();lastRun={segs,pose:rpose(),heading};activePath=segs;gotoTarget=null;waypoints=[];trail.length=0;
  send({t:"path",segs:segs.map(pts=>({pts})),heading});};
$("#exportCode").onclick=()=>{
  let segs=buildSegs(),p=rpose(),h=headingSpec();if(!segs.length&&lastRun){segs=lastRun.segs;p=lastRun.pose;h=lastRun.heading;}
  if(!segs.length){toast("Draw a path first");return;}
  const f=v=>(+v).toFixed(3),pt=q=>`{${f(q[0])}, ${f(q[1])}}`;
  const parts=segs.map(s=>`    bp::curve({${s.map(pt).join(", ")}}),`).join("\n");
  const hc={tangent:".tangent()",reverse:".reverseTangent()",constant:`.constant(${h.a})`,linear:`.linear(${h.a}, ${h.b})`,facing:`.facing({${f(h.x)}, ${f(h.y)}})`}[h.mode];
  $("#codeOut").value=`// Path drawn on the Barkhan's Pathing page (meters, degrees)\nbp::Path path = bp::chain({\n${parts}\n});\npath${hc};\n\nrobot.setPose(${f(p.x)}, ${f(p.y)}, ${(p.h*R2D).toFixed(1)});  // where the robot starts\nrobot.follow(path);\nrobot.waitUntilDone();\n`;
  $("#codeCard").style.display="";$("#codeCard").scrollIntoView({behavior:"smooth"});};
$("#copyCode").onclick=()=>{const t=$("#codeOut");t.select();try{navigator.clipboard.writeText(t.value);}catch(e){document.execCommand("copy");}toast("Copied");};
$("#closeCode").onclick=()=>$("#codeCard").style.display="none";

// ------------------------------------------------------------------ constants
const CONST=[
 ["Drive limits",["maxFwdVel","maxStrafeVel","natFwdDecel","natStrafeDecel","maxPower"]],
 ["Braking model (distance = linear·v + quadratic·v²)",["linBrakeFwd","quadBrakeFwd","linBrakeStrafe","quadBrakeStrafe","headBrakeLin","headBrakeQuad","maxBrakingPower","brakeAggression"]],
 ["Controllers",["headingP","headingI","headingD","headingKS","fwdTransPrimary","fwdTransSecondary","strafeTransPrimary","strafeTransSecondary","transThreshold","coastKV","brakeKV","tankSteerGain"]],
 ["L1 follower, tank (turn on with useL1)",["l1Distance","l1BrakeDecel","l1SpeedKP","l1TurnKP","l1MinSpeed"]],
 ["Constraints (0 = none)",["maxVel","maxAccel","maxDecel","maxPathSpeed","maxDecelScale","coastDownToVelocity"]],
 ["Behaviour",["headingDeviationTol","translationalDeviationTol","headingDriveRatio","holdTransScale","holdHeadScale","minCorrectionDist","parametricT","headingConstraint","translationalConstraint","velocityConstraint","timeoutMs"]],
 ["Localizer",["tpm0","tpm1","tpm2","fwdPodY","strafePodX","leftPodY","rightPodY","trackWidth","velFilter"]],
];
const FLAGS=["brakeAtEnd","pathSkip","cosineScale","holdEnd","useL1","imuInverted"];
function fillConst(){
  if(!cfg)return;const t=$("#constTable");
  t.innerHTML=CONST.map(([g,ks])=>`<tr><td colspan="2" style="color:var(--text);font-weight:600;padding-top:12px">${g}</td></tr>`+ks.map(k=>`<tr><td>${k}</td><td><input type="number" step="any" data-c="${k}" value="${+(+cfg[k]).toPrecision(6)}"></td></tr>`).join("")).join("")+
    `<tr><td colspan="2" style="color:var(--text);font-weight:600;padding-top:12px">Switches</td></tr>`+FLAGS.map(k=>`<tr><td>${k}</td><td><input type="checkbox" data-f="${k}"${cfg[k]?" checked":""}></td></tr>`).join("");
  t.querySelectorAll("[data-c]").forEach(i=>i.onchange=()=>{const v=+i.value;if(isFinite(v)){cfg[i.dataset.c]=v;send({t:"setConfig",cfg:{[i.dataset.c]:v},save:true});setDirty(true);}});
  t.querySelectorAll("[data-f]").forEach(i=>i.onchange=()=>{cfg[i.dataset.f]=i.checked;send({t:"setConfig",cfg:{[i.dataset.f]:i.checked},save:true});setDirty(true);});
}

// ------------------------------------------------------------------ render loop
function frame(){
  const act=id=>$("#tab-"+id).classList.contains("act");
  if(act("drive"))plots.drive.draw();
  if(act("tests")){plots.speed.draw();plots.err.draw();}
  if(act("path"))drawField();
  requestAnimationFrame(frame);
}
renderHArgs();resizeAll();drawJoys();connect();frame();
</script>
</body>
</html>
)BPHTML";
