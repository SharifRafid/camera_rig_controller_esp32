#include <WiFi.h>
#include <WebServer.h>
#include <AccelStepper.h>
#include <ArduinoJson.h>

// ============================================================
// CONFIGURATION - Adjust these to match your hardware
// ============================================================

// WiFi Access Point
const char* AP_SSID = "CameraRig";
const char* AP_PASS = "camrig123";

// DRV8825 pins
#define PIN_STEP   19
#define PIN_DIR    18
#define PIN_ENABLE 23
#define PIN_MS1    14
#define PIN_MS2    27
#define PIN_MS3    26

// Track and motor parameters
const float TRACK_LENGTH_MM  = 785.0;
// GT2 belt (2mm pitch), 20-tooth pulley = 40mm per revolution
// 200 steps/rev * 16 microsteps = 3200 steps/rev
// Physical: 3200/40 = 80 steps/mm; scaled so 35200 total steps = 785mm
const float STEPS_PER_MM     = 44.84;
const float MAX_SPEED        = 5000.0;  // steps/sec at 100% speed
const float MOVE_ACCEL       = 8000.0;  // steps/sec² – smooth ramp (~20mm to full speed)
const float STOP_ACCEL       = 80000.0; // steps/sec² – firm braking (~2mm at full speed)

// Microstepping: 1/16 (MS1=HIGH, MS2=HIGH, MS3=HIGH for DRV8825)
#define MICROSTEP_MS1 HIGH
#define MICROSTEP_MS2 HIGH
#define MICROSTEP_MS3 HIGH

// Max waypoints in a sequence
#define MAX_WAYPOINTS 20

// ============================================================
// GLOBALS
// ============================================================

AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);
WebServer server(80);

enum MotorMode { MODE_IDLE, MODE_MOVING, MODE_JOG, MODE_SEQUENCE, MODE_STOPPING };

MotorMode motorMode = MODE_IDLE;

// Sequence state
struct Waypoint {
  float posMm;
  float dwellSec;
};

Waypoint seqWaypoints[MAX_WAYPOINTS];
int seqCount      = 0;
int seqIndex      = -1;
bool seqLoop      = false;
bool seqPaused    = false;
unsigned long seqDwellStart = 0;
bool seqDwelling  = false;
String seqStatusMsg = "";

// Motor enable management
bool motorEnabled = false;
unsigned long motorIdleSince = 0;
const unsigned long MOTOR_DISABLE_DELAY_MS = 500;

// ============================================================
// HTML PAGE (embedded from index.html)
// ============================================================

const char index_html[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Camera Rig Controller</title>
<style>
*,*::before,*::after{box-sizing:border-box;margin:0;padding:0}
:root{
  --bg:#1a1a2e;--card:#16213e;--card-alt:#0f3460;
  --accent:#e94560;--accent-dim:#c73a54;
  --green:#2ecc71;--yellow:#f1c40f;--red:#e74c3c;
  --text:#eee;--text2:#aaa;--text3:#777;
  --radius:10px;--shadow:0 2px 12px rgba(0,0,0,.35);
  --font:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;
}
html{font-size:15px}
body{font-family:var(--font);background:var(--bg);color:var(--text);
  min-height:100vh;padding:0 0 2rem}
h2{font-size:1rem;font-weight:600;margin-bottom:.6rem;color:var(--text2);
  text-transform:uppercase;letter-spacing:.06em}
.header{display:flex;align-items:center;justify-content:space-between;
  padding:.8rem 1rem;background:var(--card);border-bottom:1px solid rgba(255,255,255,.06)}
.header h1{font-size:1.15rem;font-weight:700;letter-spacing:.02em}
.conn{display:flex;align-items:center;gap:.4rem;font-size:.75rem;color:var(--text2)}
.conn-dot{width:8px;height:8px;border-radius:50%;background:var(--green);
  box-shadow:0 0 6px var(--green)}
.conn-dot.off{background:var(--red);box-shadow:0 0 6px var(--red)}
.container{max-width:480px;margin:0 auto;padding:.6rem .7rem;display:flex;flex-direction:column;gap:.7rem}
.card{background:var(--card);border-radius:var(--radius);padding:1rem;box-shadow:var(--shadow)}
.status-row{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:.4rem}
.status-val{font-size:1.5rem;font-weight:700;font-variant-numeric:tabular-nums}
.status-label{font-size:.7rem;color:var(--text2);text-transform:uppercase}
.badge{display:inline-block;padding:.2rem .6rem;border-radius:20px;font-size:.7rem;font-weight:600}
.badge-idle{background:rgba(46,204,113,.15);color:var(--green)}
.badge-moving{background:rgba(241,196,15,.15);color:var(--yellow)}
.badge-seq{background:rgba(233,69,96,.15);color:var(--accent)}
.track-wrap{padding:.4rem 0}
.track-labels{display:flex;justify-content:space-between;font-size:.65rem;color:var(--text3);margin-bottom:.25rem}
.track{position:relative;height:18px;background:rgba(255,255,255,.07);border-radius:9px;cursor:pointer;touch-action:none}
.track-fill{position:absolute;left:0;top:0;height:100%;border-radius:9px;
  background:linear-gradient(90deg,var(--card-alt),var(--accent));transition:width .3s ease;pointer-events:none}
.track-thumb{position:absolute;top:50%;width:22px;height:22px;border-radius:50%;
  background:var(--accent);border:3px solid var(--text);transform:translate(-50%,-50%);
  transition:left .3s ease;cursor:grab;z-index:2;box-shadow:0 0 8px rgba(233,69,96,.5)}
.track-thumb:active{cursor:grabbing;transform:translate(-50%,-50%) scale(1.15)}
.wp-marker{position:absolute;top:-4px;width:2px;height:26px;background:var(--yellow);
  border-radius:1px;transform:translateX(-50%);opacity:.7;pointer-events:none;z-index:1}
.btn{display:inline-flex;align-items:center;justify-content:center;gap:.3rem;
  border:none;border-radius:var(--radius);cursor:pointer;font-family:var(--font);
  font-size:.85rem;font-weight:600;padding:.55rem 1rem;transition:all .15s;
  color:var(--text);user-select:none;-webkit-user-select:none;touch-action:manipulation}
.btn:active{transform:scale(.96)}
.btn-accent{background:var(--accent)}
.btn-accent:active{background:var(--accent-dim)}
.btn-outline{background:transparent;border:1.5px solid rgba(255,255,255,.15)}
.btn-outline:active{background:rgba(255,255,255,.06)}
.btn-card{background:var(--card-alt)}
.btn-card:active{background:#0b2a4d}
.btn-sm{padding:.35rem .7rem;font-size:.75rem;border-radius:8px}
.btn-icon{width:44px;height:44px;padding:0;font-size:1.3rem;border-radius:50%}
.btn-danger{background:var(--red)}
.btn-danger:active{background:#c0392b}
.btn-success{background:var(--green)}
.btn-success:active{background:#27ae60}
.home-section{display:flex;flex-direction:column;gap:.6rem}
.home-actions{display:flex;gap:.5rem;flex-wrap:wrap}
.home-note{font-size:.72rem;color:var(--text3);line-height:1.4}
.jog-row{display:flex;align-items:center;justify-content:center;gap:1.2rem;margin:.6rem 0}
.jog-btn{width:64px;height:64px;font-size:1.6rem;border-radius:50%;
  background:var(--card-alt);border:2px solid rgba(255,255,255,.1)}
.jog-btn:active{background:var(--accent);border-color:var(--accent)}
.slider-row{display:flex;align-items:center;gap:.6rem}
.slider-row label{font-size:.75rem;color:var(--text2);white-space:nowrap}
.slider-val{font-size:.8rem;font-weight:700;min-width:2.5rem;text-align:right;font-variant-numeric:tabular-nums}
input[type=range]{-webkit-appearance:none;appearance:none;flex:1;height:6px;
  border-radius:3px;background:rgba(255,255,255,.1);outline:none}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:20px;height:20px;
  border-radius:50%;background:var(--accent);cursor:pointer;border:2px solid var(--text)}
.moveto-row{display:flex;gap:.4rem;align-items:center;margin-top:.4rem}
input[type=number]{background:rgba(255,255,255,.07);border:1px solid rgba(255,255,255,.12);
  color:var(--text);border-radius:8px;padding:.45rem .6rem;font-size:.85rem;
  font-family:var(--font);width:100%;outline:none}
input[type=number]:focus{border-color:var(--accent)}
input[type=number]::-webkit-inner-spin-button{opacity:.5}
.seq-presets{display:flex;gap:.4rem;margin-bottom:.7rem;flex-wrap:wrap}
.wp-list{display:flex;flex-direction:column;gap:.45rem;margin-bottom:.7rem;max-height:260px;overflow-y:auto}
.wp-item{display:flex;align-items:center;gap:.4rem;background:rgba(255,255,255,.04);
  border-radius:8px;padding:.45rem .5rem;border:1px solid rgba(255,255,255,.06)}
.wp-item.active{border-color:var(--accent);background:rgba(233,69,96,.08)}
.wp-num{font-size:.7rem;color:var(--text3);min-width:1.2rem;font-weight:700}
.wp-field{display:flex;flex-direction:column;gap:.15rem;flex:1}
.wp-field span{font-size:.6rem;color:var(--text3);text-transform:uppercase}
.wp-field input{width:100%;padding:.3rem .4rem;font-size:.8rem}
.wp-reorder{display:flex;flex-direction:column;gap:.1rem}
.wp-reorder button{background:none;border:none;color:var(--text3);cursor:pointer;
  font-size:.75rem;padding:.1rem .25rem;line-height:1}
.wp-reorder button:active{color:var(--text)}
.wp-del{background:none;border:none;color:var(--red);cursor:pointer;font-size:1rem;padding:.2rem .3rem}
.wp-actions{display:flex;gap:.4rem;flex-wrap:wrap}
.seq-controls{display:flex;align-items:center;gap:.5rem;margin-top:.7rem;flex-wrap:wrap}
.loop-label{display:flex;align-items:center;gap:.35rem;font-size:.75rem;color:var(--text2);cursor:pointer;margin-left:auto}
.loop-label input{accent-color:var(--accent)}
.seq-status{font-size:.75rem;color:var(--text2);margin-top:.4rem;min-height:1.1rem}
.toast{position:fixed;bottom:1.2rem;left:50%;transform:translateX(-50%) translateY(80px);
  background:var(--card);border:1px solid rgba(255,255,255,.1);color:var(--text);
  padding:.55rem 1.2rem;border-radius:var(--radius);font-size:.8rem;box-shadow:var(--shadow);
  transition:transform .3s ease,opacity .3s ease;opacity:0;z-index:100;white-space:nowrap}
.toast.show{transform:translateX(-50%) translateY(0);opacity:1}
::-webkit-scrollbar{width:4px}
::-webkit-scrollbar-track{background:transparent}
::-webkit-scrollbar-thumb{background:rgba(255,255,255,.12);border-radius:2px}
</style>
</head>
<body>
<div class="header">
  <h1>Camera Rig Controller</h1>
  <div class="conn"><span class="conn-dot" id="connDot"></span><span id="connText">Connected</span></div>
</div>
<div class="container">
  <div class="card">
    <div class="status-row">
      <div>
        <div class="status-val" id="posDisplay">0.0 mm</div>
        <div class="status-label" id="posPct">0.0% of track</div>
      </div>
      <span class="badge badge-idle" id="motorBadge">Idle</span>
    </div>
  </div>
  <div class="card">
    <h2>Track Position</h2>
    <div class="track-wrap">
      <div class="track-labels"><span>0 mm</span><span id="trackEndLabel">785 mm</span></div>
      <div class="track" id="track">
        <div class="track-fill" id="trackFill"></div>
        <div class="track-thumb" id="trackThumb"></div>
      </div>
    </div>
  </div>
  <div class="card home-section">
    <h2>Home / Calibration</h2>
    <p class="home-note">Move the carriage to the leftmost position, then press <strong>Set Home Here</strong>.</p>
    <div class="home-actions">
      <button class="btn btn-accent" onclick="setHome()">Set Home Here</button>
      <button class="btn btn-card" onclick="goHome()">Go Home</button>
    </div>
  </div>
  <div class="card">
    <h2>Manual Controls</h2>
    <div class="jog-row">
      <button class="btn jog-btn" id="jogLeft" aria-label="Jog Left">&#9664;</button>
      <div style="text-align:center">
        <div style="font-size:.7rem;color:var(--text3)">JOG</div>
      </div>
      <button class="btn jog-btn" id="jogRight" aria-label="Jog Right">&#9654;</button>
    </div>
    <div class="slider-row">
      <label>Speed</label>
      <input type="range" id="speedSlider" min="1" max="100" value="50">
      <span class="slider-val" id="speedVal">50%</span>
    </div>
    <div class="moveto-row">
      <input type="number" id="moveToInput" placeholder="Position (mm)" min="0" step="1">
      <button class="btn btn-card btn-sm" onclick="moveToPosition()">Go</button>
    </div>
  </div>
  <div class="card">
    <h2>Programmable Sequence</h2>
    <div class="seq-presets">
      <button class="btn btn-outline btn-sm" onclick="presetSlide()">Slide L&#8594;R</button>
      <button class="btn btn-outline btn-sm" onclick="presetPingPong()">Ping Pong</button>
    </div>
    <div class="wp-list" id="wpList"></div>
    <div class="wp-actions">
      <button class="btn btn-card btn-sm" onclick="addWaypoint()">+ Add Waypoint</button>
      <button class="btn btn-outline btn-sm" onclick="clearWaypoints()">Clear All</button>
    </div>
    <div class="seq-controls">
      <button class="btn btn-success btn-sm" id="seqPlayBtn" onclick="seqPlay()">&#9654; Play</button>
      <button class="btn btn-outline btn-sm" id="seqPauseBtn" onclick="seqPause()" disabled>&#10074;&#10074; Pause</button>
      <button class="btn btn-danger btn-sm" id="seqStopBtn" onclick="seqStop()" disabled>&#9632; Stop</button>
      <label class="loop-label"><input type="checkbox" id="loopCheck"> Loop</label>
    </div>
    <div class="seq-status" id="seqStatus"></div>
  </div>
</div>
<div style="text-align:center;padding:1.2rem 0 .5rem;font-size:.65rem;color:var(--text3)">by @sharifrafid</div>
<div class="toast" id="toast"></div>
<script>
const TRACK_LENGTH_MM=785;
const state={homeSet:false,currentPos:0,speed:50,motorState:'idle',waypoints:[],seqIndex:-1,seqRunning:false,seqPaused:false,loopEnabled:false,connected:false};
let wpNeedsRender=true,prevSeqRunning=false;
const $=id=>document.getElementById(id);
async function api(method,path,body){try{const opts={method};if(body!==undefined){opts.headers={'Content-Type':'application/json'};opts.body=JSON.stringify(body)}const r=await fetch(path,opts);if(!r.ok)throw new Error(r.status);setConnected(true);return await r.json()}catch(e){setConnected(false);return null}}
async function apiSetHome(){const r=await api('POST','/api/home');if(r){state.homeSet=true;toast('Home position set')}}
async function apiMoveTo(pos){pos=clamp(pos,0,TRACK_LENGTH_MM);await api('POST','/api/move',{pos})}
async function apiJog(dir,speed){await api('POST','/api/jog',{dir,speed})}
async function apiStop(){await api('POST','/api/stop')}
async function apiRunSequence(waypoints,loop){await api('POST','/api/sequence',{waypoints,loop})}
async function apiPauseSequence(){await api('POST','/api/pause')}
async function pollStatus(){const r=await api('GET','/api/status');if(!r)return;state.currentPos=r.pos;state.motorState=r.state;state.seqRunning=r.state==='sequence';state.seqIndex=r.seqIndex!==undefined?r.seqIndex:-1;if(r.seqStatus)$('seqStatus').textContent=r.seqStatus;updateUI()}
function clamp(v,lo,hi){return Math.max(lo,Math.min(hi,v))}
function setConnected(ok){if(state.connected===ok)return;state.connected=ok;$('connDot').className='conn-dot'+(ok?'':' off');$('connText').textContent=ok?'Connected':'Disconnected'}
function toast(msg){const el=$('toast');el.textContent=msg;el.classList.add('show');setTimeout(()=>el.classList.remove('show'),2000)}
function updateUI(){const pct=TRACK_LENGTH_MM>0?(state.currentPos/TRACK_LENGTH_MM)*100:0;$('posDisplay').textContent=state.currentPos.toFixed(1)+' mm';$('posPct').textContent=pct.toFixed(1)+'% of track';$('trackFill').style.width=pct+'%';$('trackThumb').style.left=pct+'%';$('trackEndLabel').textContent=TRACK_LENGTH_MM+' mm';const badge=$('motorBadge');badge.className='badge';if(state.motorState==='idle'){badge.textContent='Idle';badge.classList.add('badge-idle')}else if(state.motorState==='moving'){badge.textContent='Moving';badge.classList.add('badge-moving')}else{badge.textContent='Running Sequence';badge.classList.add('badge-seq')}$('moveToInput').max=TRACK_LENGTH_MM;updateSeqButtons();if(wpNeedsRender||state.seqRunning!==prevSeqRunning){wpNeedsRender=false;prevSeqRunning=state.seqRunning;renderWaypoints();renderWaypointMarkers()}else{updateWaypointHighlight()}}
function updateWaypointHighlight(){const items=$('wpList').querySelectorAll('.wp-item');items.forEach((item,i)=>{item.classList.toggle('active',state.seqRunning&&state.seqIndex===i)})}
function setHome(){apiSetHome()}
function goHome(){if(state.motorState!=='idle')return toast('Motor is busy');apiMoveTo(0);toast('Moving to home')}
function startJog(dir){if(state.seqRunning)return;apiJog(dir,state.speed)}
function stopJog(){apiStop()}
function setupJogButtons(){['jogLeft','jogRight'].forEach(id=>{const el=$(id);const dir=id==='jogLeft'?'left':'right';el.addEventListener('pointerdown',e=>{e.preventDefault();startJog(dir)});el.addEventListener('pointerup',e=>{e.preventDefault();stopJog()});el.addEventListener('pointerleave',e=>{e.preventDefault();stopJog()});el.addEventListener('pointercancel',e=>{e.preventDefault();stopJog()})})}
$('speedSlider').addEventListener('input',e=>{state.speed=parseInt(e.target.value);$('speedVal').textContent=state.speed+'%'});
function moveToPosition(){const val=parseFloat($('moveToInput').value);if(isNaN(val))return toast('Enter a valid position');if(val<0||val>TRACK_LENGTH_MM)return toast('Out of range (0-'+TRACK_LENGTH_MM+')');if(state.motorState!=='idle')return toast('Motor is busy');apiMoveTo(val)}
function setupTrackDrag(){const track=$('track');track.addEventListener('pointerup',e=>{if(state.seqRunning)return;const rect=track.getBoundingClientRect();const pct=clamp((e.clientX-rect.left)/rect.width*100,0,100);const pos=Math.round(pct/100*TRACK_LENGTH_MM);apiMoveTo(pos)})}
function addWaypoint(pos,dwell){state.waypoints.push({pos:pos!==undefined?pos:Math.round(state.currentPos),dwell:dwell!==undefined?dwell:2});wpNeedsRender=true;updateUI()}
function removeWaypoint(i){state.waypoints.splice(i,1);wpNeedsRender=true;updateUI()}
function moveWaypoint(i,dir){const j=i+dir;if(j<0||j>=state.waypoints.length)return;[state.waypoints[i],state.waypoints[j]]=[state.waypoints[j],state.waypoints[i]];wpNeedsRender=true;updateUI()}
function clearWaypoints(){if(state.seqRunning)return toast('Stop the sequence first');state.waypoints=[];wpNeedsRender=true;updateUI()}
function renderWaypoints(){const list=$('wpList');if(!state.waypoints.length){list.innerHTML='<div style="font-size:.75rem;color:var(--text3);text-align:center;padding:.5rem">No waypoints added yet</div>';return}list.innerHTML=state.waypoints.map((wp,i)=>{const isActive=state.seqRunning&&state.seqIndex===i;return'<div class="wp-item'+(isActive?' active':'')+'"><span class="wp-num">'+(i+1)+'</span><div class="wp-field"><span>Pos (mm)</span><input type="number" value="'+wp.pos+'" min="0" max="'+TRACK_LENGTH_MM+'" step="1" onchange="state.waypoints['+i+'].pos=clamp(+this.value,0,'+TRACK_LENGTH_MM+');renderWaypointMarkers()" '+(state.seqRunning?'disabled':'')+'></div><div class="wp-field"><span>Wait (s)</span><input type="number" value="'+wp.dwell+'" min="0" max="999" step="0.5" onchange="state.waypoints['+i+'].dwell=Math.max(0,+this.value)" '+(state.seqRunning?'disabled':'')+'></div><div class="wp-reorder"><button onclick="moveWaypoint('+i+',-1)" '+(state.seqRunning?'disabled':'')+'>&#9650;</button><button onclick="moveWaypoint('+i+',1)" '+(state.seqRunning?'disabled':'')+'>&#9660;</button></div><button class="wp-del" onclick="removeWaypoint('+i+')" '+(state.seqRunning?'disabled':'')+'>&times;</button></div>'}).join('')}
function renderWaypointMarkers(){document.querySelectorAll('.wp-marker').forEach(el=>el.remove());const track=$('track');state.waypoints.forEach(wp=>{const marker=document.createElement('div');marker.className='wp-marker';marker.style.left=(wp.pos/TRACK_LENGTH_MM*100)+'%';track.appendChild(marker)})}
function presetSlide(){if(state.seqRunning)return toast('Stop the sequence first');state.waypoints=[{pos:0,dwell:1},{pos:TRACK_LENGTH_MM,dwell:1}];$('loopCheck').checked=false;state.loopEnabled=false;wpNeedsRender=true;updateUI();toast('Loaded Slide L\u2192R preset')}
function presetPingPong(){if(state.seqRunning)return toast('Stop the sequence first');state.waypoints=[{pos:0,dwell:1},{pos:TRACK_LENGTH_MM,dwell:1},{pos:0,dwell:1}];$('loopCheck').checked=true;state.loopEnabled=true;wpNeedsRender=true;updateUI();toast('Loaded Ping Pong preset')}
function seqPlay(){if(!state.waypoints.length)return toast('Add waypoints first');if(state.seqPaused){apiPauseSequence();return}if(state.seqRunning)return;state.loopEnabled=$('loopCheck').checked;apiRunSequence(state.waypoints,state.loopEnabled)}
function seqPause(){apiPauseSequence()}
function seqStop(){apiStop();state.seqRunning=false;state.seqPaused=false;state.seqIndex=-1;$('seqPauseBtn').innerHTML='&#10074;&#10074; Pause';$('seqStatus').textContent='Stopped';wpNeedsRender=true;updateUI()}
function updateSeqButtons(){$('seqPlayBtn').disabled=state.seqRunning;$('seqPauseBtn').disabled=!state.seqRunning;$('seqStopBtn').disabled=!state.seqRunning}
$('loopCheck').addEventListener('change',e=>{state.loopEnabled=e.target.checked});
setupJogButtons();setupTrackDrag();updateUI();setInterval(pollStatus,300);
</script>
</body>
</html>)rawliteral";

// ============================================================
// HELPER FUNCTIONS
// ============================================================

float stepsToMm(long steps) {
  return (float)steps / STEPS_PER_MM;
}

long mmToSteps(float mm) {
  return (long)(mm * STEPS_PER_MM);
}

float getCurrentPosMm() {
  return stepsToMm(stepper.currentPosition());
}

const char* getMotorStateStr() {
  switch (motorMode) {
    case MODE_MOVING:   return "moving";
    case MODE_JOG:      return "moving";
    case MODE_STOPPING: return "moving";
    case MODE_SEQUENCE: return "sequence";
    default:            return "idle";
  }
}

void enableMotor() {
  if (!motorEnabled) {
    digitalWrite(PIN_ENABLE, LOW);  // DRV8825 active LOW
    motorEnabled = true;
  }
}

void disableMotor() {
  if (motorEnabled) {
    digitalWrite(PIN_ENABLE, HIGH);
    motorEnabled = false;
  }
}

void goIdle() {
  stepper.setAcceleration(MOVE_ACCEL);
  stepper.setMaxSpeed(MAX_SPEED);
  motorMode = MODE_IDLE;
  motorIdleSince = millis();
}

// Graceful stop: uses high deceleration, then coasts to a halt via MODE_STOPPING
void initiateStop() {
  if (motorMode == MODE_IDLE || motorMode == MODE_STOPPING) return;

  stepper.setAcceleration(STOP_ACCEL);
  stepper.stop();  // AccelStepper computes a short decel target at STOP_ACCEL
  motorMode = MODE_STOPPING;
  seqIndex = -1;
  seqDwelling = false;
  seqPaused = false;
  seqStatusMsg = "";
}

void sendJsonOk() {
  server.send(200, "application/json", "{\"ok\":true}");
}

// ============================================================
// API HANDLERS
// ============================================================

void handleRoot() {
  server.send_P(200, "text/html", index_html);
}

void handleSetHome() {
  stepper.setCurrentPosition(0);
  goIdle();
  sendJsonOk();
}

void handleMove() {
  StaticJsonDocument<128> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) { server.send(400, "application/json", "{\"error\":\"bad json\"}"); return; }

  float pos = doc["pos"] | 0.0f;
  pos = constrain(pos, 0.0f, TRACK_LENGTH_MM);

  enableMotor();
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(MOVE_ACCEL);

  long targetSteps = mmToSteps(pos);
  stepper.moveTo(targetSteps);
  motorMode = MODE_MOVING;
  sendJsonOk();
}

void handleJog() {
  StaticJsonDocument<128> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) { server.send(400, "application/json", "{\"error\":\"bad json\"}"); return; }

  const char* dir = doc["dir"] | "right";
  int speed = doc["speed"] | 50;

  float speedSteps = MAX_SPEED * (speed / 100.0f);

  enableMotor();
  stepper.setAcceleration(MOVE_ACCEL);
  stepper.setMaxSpeed(speedSteps);

  if (strcmp(dir, "left") == 0) {
    stepper.moveTo(0);
  } else {
    stepper.moveTo(mmToSteps(TRACK_LENGTH_MM));
  }

  motorMode = MODE_JOG;
  sendJsonOk();
}

void handleStop() {
  initiateStop();
  sendJsonOk();
}

void handleSequence() {
  StaticJsonDocument<2048> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) { server.send(400, "application/json", "{\"error\":\"bad json\"}"); return; }

  JsonArray wps = doc["waypoints"].as<JsonArray>();
  seqCount = 0;
  for (JsonObject wp : wps) {
    if (seqCount >= MAX_WAYPOINTS) break;
    seqWaypoints[seqCount].posMm = wp["pos"] | 0.0f;
    seqWaypoints[seqCount].dwellSec = wp["dwell"] | 0.0f;
    seqWaypoints[seqCount].posMm = constrain(seqWaypoints[seqCount].posMm, 0.0f, TRACK_LENGTH_MM);
    seqCount++;
  }

  seqLoop = doc["loop"] | false;
  seqIndex = 0;
  seqDwelling = false;
  seqPaused = false;

  enableMotor();
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(MOVE_ACCEL);
  motorMode = MODE_SEQUENCE;

  stepper.moveTo(mmToSteps(seqWaypoints[0].posMm));
  seqStatusMsg = "Moving to waypoint 1";

  sendJsonOk();
}

void handlePause() {
  if (motorMode == MODE_SEQUENCE) {
    seqPaused = !seqPaused;
    if (seqPaused) {
      stepper.setAcceleration(STOP_ACCEL);
      stepper.stop();
      seqStatusMsg = "Paused at waypoint " + String(seqIndex + 1);
    } else {
      stepper.setAcceleration(MOVE_ACCEL);
      stepper.setMaxSpeed(MAX_SPEED);
      if (!seqDwelling && seqIndex < seqCount) {
        stepper.moveTo(mmToSteps(seqWaypoints[seqIndex].posMm));
      }
      seqStatusMsg = "Resuming...";
    }
  }
  sendJsonOk();
}

void handleStatus() {
  StaticJsonDocument<256> doc;
  doc["pos"] = getCurrentPosMm();
  doc["state"] = getMotorStateStr();
  doc["seqIndex"] = seqIndex;
  doc["seqStatus"] = seqStatusMsg;

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// ============================================================
// SEQUENCE LOGIC (called from loop)
// ============================================================

void updateSequence() {
  if (motorMode != MODE_SEQUENCE || seqPaused) return;
  if (seqIndex < 0 || seqIndex >= seqCount) return;

  if (seqDwelling) {
    unsigned long elapsed = millis() - seqDwellStart;
    float dwellMs = seqWaypoints[seqIndex].dwellSec * 1000.0f;
    if (elapsed >= (unsigned long)dwellMs) {
      // Dwell complete, advance to next waypoint
      seqDwelling = false;
      seqIndex++;
      if (seqIndex >= seqCount) {
        if (seqLoop) {
          seqIndex = 0;
        } else {
          goIdle();
          seqStatusMsg = "Sequence complete";
          return;
        }
      }
      stepper.moveTo(mmToSteps(seqWaypoints[seqIndex].posMm));
      seqStatusMsg = "Moving to waypoint " + String(seqIndex + 1);
    } else {
      float remaining = (dwellMs - elapsed) / 1000.0f;
      seqStatusMsg = "At waypoint " + String(seqIndex + 1) + " - waiting " + String(remaining, 1) + "s";
    }
  } else {
    // Moving to waypoint
    if (stepper.distanceToGo() == 0) {
      // Arrived at waypoint, start dwelling
      seqDwelling = true;
      seqDwellStart = millis();
      seqStatusMsg = "At waypoint " + String(seqIndex + 1) + " - waiting " + String(seqWaypoints[seqIndex].dwellSec, 1) + "s";
    } else {
      seqStatusMsg = "Moving to waypoint " + String(seqIndex + 1) + " (" + String(seqWaypoints[seqIndex].posMm, 0) + " mm)";
    }
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);
  Serial.println("Camera Rig Controller starting...");

  // Microstepping pins
  pinMode(PIN_MS1, OUTPUT);
  pinMode(PIN_MS2, OUTPUT);
  pinMode(PIN_MS3, OUTPUT);
  digitalWrite(PIN_MS1, MICROSTEP_MS1);
  digitalWrite(PIN_MS2, MICROSTEP_MS2);
  digitalWrite(PIN_MS3, MICROSTEP_MS3);

  // Enable pin – start disabled (HIGH), enable on demand
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, HIGH);
  motorEnabled = false;

  // Stepper config
  stepper.setMaxSpeed(MAX_SPEED);
  stepper.setAcceleration(MOVE_ACCEL);
  stepper.setCurrentPosition(0);

  // WiFi Access Point
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP started. Connect to WiFi: ");
  Serial.println(AP_SSID);
  Serial.print("Open browser at: http://");
  Serial.println(WiFi.softAPIP());

  // Web server routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/home", HTTP_POST, handleSetHome);
  server.on("/api/move", HTTP_POST, handleMove);
  server.on("/api/jog", HTTP_POST, handleJog);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/sequence", HTTP_POST, handleSequence);
  server.on("/api/pause", HTTP_POST, handlePause);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.begin();

  Serial.println("Web server started on port 80");
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  server.handleClient();

  switch (motorMode) {
    case MODE_MOVING:
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        goIdle();
      }
      break;

    case MODE_JOG:
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        goIdle();
      }
      break;

    case MODE_SEQUENCE:
      stepper.run();  // always run to allow deceleration during pause
      updateSequence();
      break;

    case MODE_STOPPING:
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        goIdle();
      }
      break;

    case MODE_IDLE:
    default:
      if (motorEnabled && (millis() - motorIdleSince >= MOTOR_DISABLE_DELAY_MS)) {
        disableMotor();
      }
      break;
  }
}
