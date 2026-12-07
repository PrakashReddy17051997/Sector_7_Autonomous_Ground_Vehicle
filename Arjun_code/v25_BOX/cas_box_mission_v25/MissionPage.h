#pragma once
// MissionPage - phone dashboard of cas_box_mission ("/"). Style of the drift-trim page.
// Network: status every 0.5 s (mission + log), heartbeat 0.25 s while the mission is active. v3: no camera.
static const char kMissionPage[] PROGMEM = R"rawpage(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>Mission v20</title><style>
*{box-sizing:border-box}body{margin:0;font-family:system-ui,sans-serif;background:#0f1419;color:#e6e6e6;padding-bottom:110px}
.wrap{max-width:560px;margin:0 auto;padding:10px}h1{font-size:20px;margin:6px 0 8px}
.chips span{display:inline-block;padding:3px 9px;border-radius:12px;margin:2px;font-size:13px;background:#2a2f36}
.ok{background:#1f5f3a!important}.bad{background:#7a2525!important}.rec{background:#a33!important}
.card{background:#1a2027;border-radius:12px;padding:12px;margin:10px 0}
.big{font-size:23px;font-weight:700}.mid{font-size:17px}.small{font-size:13px;color:#9aa4ad}
.q{background:#24324a;border:2px solid #4ea1ff;border-radius:10px;padding:10px;margin-top:10px;font-size:17px}
.nums{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-top:10px}.nums div{background:#141a20;border-radius:8px;padding:8px}
.nums b{display:block;font-size:24px}
button,.pad,.chips,summary{-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;-webkit-tap-highlight-color:transparent}
button{font-size:17px;padding:13px;border-radius:10px;border:0;background:#2f6fd0;color:#fff;width:100%;margin:5px 0}
button.g{background:#2a8a4a}button.o{background:#3a4656}button:disabled{background:#3a3f46;color:#888}
.step{border-left:4px solid #3a3f46;padding:6px 10px;margin:8px 0}.step.done{border-color:#2fa060}.step.now{border-color:#4ea1ff;background:#18222e}
.step b{font-size:15px}
#stop{position:fixed;left:10px;right:10px;bottom:10px;max-width:540px;margin:0 auto;background:#c62828;font-size:24px;padding:20px;font-weight:700}
details{background:#1a2027;border-radius:12px;padding:10px 12px;margin:10px 0}summary{font-size:17px;font-weight:600}
.pad{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-top:8px}.pad button{padding:24px 0;font-size:26px;background:#3a4656;touch-action:none;user-select:none}
pre{white-space:pre-wrap;font-size:12px;color:#c9d1d9;margin:4px 0}table{width:100%;font-size:13px;border-collapse:collapse}td{padding:4px;border-bottom:1px solid #2a2f36}
input{font-size:16px;padding:6px;width:90px;border-radius:6px;border:0}label{font-size:14px}
</style></head><body><div class="wrap">
<h1>Mission v16: B &rarr; open sea &rarr; Block I &middot; Box 7</h1>
<div class="chips"><span id="cR">Rover</span><span id="cI">IMU</span><span id="cL">LiDAR</span><span id="cB">Battery</span><span id="cG">GPS</span><span id="cLog">Log</span><span id="cN">Page</span><span id="cT">Tap start: off</span><button id="tapX" style="display:none;padding:4px 12px;margin:2px">Cancel</button></div>

<div class="card"><div class="big" id="state">-</div><div class="small" id="msg"></div>
<div class="q" id="qbox" style="display:none"><div id="qtext"></div><div id="qbtn"></div></div>
<div id="tmBar" style="display:none;background:#3a2f10;border:2px solid #e0b030;border-radius:10px;padding:8px 10px;margin-top:10px;font-size:16px">&#9201; Timed start at <b id="tmAt"></b> &middot; in <b id="tmLeft"></b> <button class="o" style="width:auto;padding:6px 12px;margin:0 0 0 8px;background:#7a2525" onclick="tmOff()">Abort</button></div>
<div id="actions"></div>
<div class="nums"><div><span class="small" id="dLab">driven</span><b id="dist">-</b></div><div><span class="small">ahead (LiDAR)</span><b id="front">-</b></div><div><span class="small" id="xLab">pillars</span><b id="x3">-</b></div></div></div>

<div class="card"><b>Speed</b>
<div style="display:flex;align-items:center;gap:10px"><svg viewBox="0 0 120 70" width="150" height="88" aria-label="speedometer">
<path d="M10 62 A50 50 0 0 1 110 62" fill="none" stroke="#2a2f36" stroke-width="10"/>
<path id="spArc" d="M10 62 A50 50 0 0 1 110 62" fill="none" stroke="#4cd07d" stroke-width="10" stroke-dasharray="0 158"/>
<line id="spNeedle" x1="60" y1="62" x2="60" y2="18" stroke="#e6e6e6" stroke-width="3" stroke-linecap="round"/>
<text x="10" y="70" fill="#9aa4ad" font-size="8">0</text><text x="98" y="70" fill="#9aa4ad" font-size="8">0.5</text></svg>
<div><b id="spNow" style="font-size:26px">-</b> <span class="small">m/s (wheel command)</span><div class="small" id="spSet">-</div></div></div>
<div style="display:flex;gap:8px"><button class="o" onclick="spd(-1)">&minus; slower</button><button class="o" onclick="spd(0)">normal</button><button class="o" onclick="spd(1)">+ faster</button></div>
<div class="small">Override for forward driving in every leg (turns always full power). Stops stay gentle ramps.</div></div>

<div class="card"><b>Steps</b>
<div class="step" id="s1"><b>1 &middot; Leg 1: along the left wall of B</b><div class="small" id="t1">Place the rover at the start, parallel to the B wall, wall on the LEFT. Press Start.</div></div>
<div class="step" id="s2"><b>2 &middot; Right turn at the structure (by itself)</b><div class="small" id="t2">It looks for the structure beside the turn pillar (5.4 m after the B gap) and turns 0.6 m past it - people beside or behind it do not count. Turn now / Turn later +1 m still work.</div></div>
<div class="step" id="s3"><b>3 &middot; Turn check</b><div class="small" id="t3">After the turn it checks the heading (perpendicular to the B wall) and goes straight.</div></div>
<div class="step" id="s4"><b>4 &middot; Open sea: straight to the end wall</b><div class="small" id="t4">Landmark corridor: B wall behind, then the tree/post row on the left (keeps 6.5 m), the building front (3 m), the end wall. Stops 1.5 m before the end wall.</div></div>
<div class="step" id="s5"><b>5 &middot; Leg 3: turn right, follow the left wall until it ends</b><div class="small" id="t5">At the open-sea end wall it turns right and follows that wall (on its left). Stops when the wall ends.</div></div>
<div class="step" id="s6"><b>6 &middot; T3 left + leg 4 to Block I</b><div class="small" id="t6">Turns LEFT at the arcade end, follows the next wall (1.0 m, power 0.30), then the interlock walkway, the railings (0.6 m to the right railing), up the ramp; stops at the door. Stuck at an edge: climb push, back up 0.25 m, push again.</div></div>
<div class="step" id="s7"><b>7 &middot; Finish: save the log</b><div class="small" id="t7">Then download the log file below and send it to me.</div></div></div>


<div class="card"><b>Live</b><pre id="live">-</pre></div>

<details id="manBox"><summary>Manual drive (hold a button) - always logged</summary>
<div class="small">Touching a button during an autonomous run = you take over. Turns use full power. CLIMB: for an edge (cobbles -> interlock), only if nothing is right in front.</div>
<div class="pad"><span></span><button data-l="0.2" data-r="0.2">&#9650;</button><span></span>
<button data-l="-0.3" data-r="0.3">&#10226;</button><button data-l="-0.15" data-r="-0.15">&#9660;</button><button data-l="0.3" data-r="-0.3">&#10227;</button></div>
<button id="climb" style="background:#8a5a00;touch-action:none;user-select:none">CLIMB edge (hold: 0.35 for max 1.5 s)</button></details>

<div class="card"><b>Log</b> <span class="small" id="lgInfo"></span>
<div style="display:flex;gap:8px"><button class="o" id="lgStart">Start log</button><button class="o" id="lgStop">Stop log</button><button class="o" id="lgMark">Mark</button></div>
<table id="files"></table><button class="o" id="lgClr" style="background:#7a2525">Delete all logs</button></div>

<details id="tmBox"><summary>Scheduled start</summary>
<div class="small" id="tmClock">-</div>
<label>start at (your local time) <input id="tmTime" type="time" step="1" style="width:150px"></label>
<div style="display:flex;gap:8px"><button class="o" onclick="tmIn(1)">in 1 min</button><button class="o" onclick="tmIn(5)">in 5 min</button><button class="o" onclick="tmIn(10)">in 10 min</button></div>
<button class="g" id="tmSet">Set start time</button><button class="o" id="tmAbort" style="background:#7a2525;display:none">Abort countdown</button>
<div class="mid" id="tmMsg"></div>
<div class="small">The box starts the mission by itself at this time, also with no phone connected. STOP, a start by hand or manual driving cancels it. Not kept after a restart of the box.</div></details>

<details><summary>Settings</summary>
<label>speed <input id="eSpeed" type="number" step="0.01"></label> <label>turn right after (m) <input id="eT1" type="number" step="0.5"></label><br>
<label>open sea length (m) <input id="eL2" type="number" step="1"></label> <label>stop before end wall (m) <input id="eEnd" type="number" step="0.1"></label><br>
<label>crab prior (deg) <input id="eCrab" type="number" step="0.5"></label><br>
<label><input id="eAuto" type="checkbox"> turn by itself (off = stop and ask me)</label><br>
<label><input id="eL3" type="checkbox"> after the open sea: turn right + follow the left wall until it ends</label><br>
<label>wall has ended after (m without wall) <input id="eWend" type="number" step="0.5"></label><br>
<label><input id="eL4" type="checkbox"> after leg 3: T3 left + follow the next left wall</label><br>
<label>turn when the last pillar is (m) behind <input id="ePpast" type="number" step="0.05"></label><br>
<label><input id="eRows" type="checkbox"> open sea: follow the landmark rows</label><br>
<label>strip to left tree/post row (m) <input id="eRowoff" type="number" step="0.1"></label> <label>strip to left building (m) <input id="eBldoff" type="number" step="0.1"></label><br>
<label>open sea heading trim (deg, normally 0) <input id="eTrim" type="number" step="0.5"></label><br>
<label>last leg: distance to the wall (m) <input id="eL4wall" type="number" step="0.1"></label> <label>leg 3: distance to the wall (m) <input id="eL3wall" type="number" step="0.05"></label><br>
<label>LiDAR near intensity filter (0 = off) <input id="eNinten" type="number" step="5"></label><br>
<label>turn this far past the structure (m) <input id="eSpast" type="number" step="0.05"></label><br>
<label>leg 4 power (interlock) <input id="eL4speed" type="number" step="0.01"></label> <label>edge climb push <input id="eClimbp" type="number" step="0.01"></label><br>
<label>side PID kp <input id="eKp" type="number" step="1"></label> <label>ki <input id="eKi" type="number" step="0.1"></label> <label>kd <input id="eKd" type="number" step="1"></label><br>
<label>distance to the entrance board (m) <input id="eBside" type="number" step="0.05"></label> <label>board heading offset (deg) <input id="eBoff" type="number" step="0.5"></label>
<button class="o" id="eSave">Save settings</button></details>
</div>
<button id="stop">&#9632; STOP</button>
<script>
const $=id=>document.getElementById(id);let M=null,G=null,T=null,setDone=false,rDone=false,cDone=false,xDone=false;
const PID=Math.floor(Math.random()*1e9);let seq=0,holdT=null;
function chip(id,ok,t,cls){const e=$(id);e.textContent=t;e.className=cls||(ok?'ok':'bad');}
const cmd=c=>fetch('/mis/cmd?c='+c,{cache:'no-store'}).then(poll);
function btn(t,c,cl){return "<button class='"+(cl||'')+"' onclick=\"cmd('"+c+"')\">"+t+"</button>";}
async function dl(n){try{const b=await (await fetch('/log/file?name='+n,{cache:'no-store'})).blob();const a=document.createElement('a');a.href=URL.createObjectURL(b);a.download=n;document.body.appendChild(a);a.click();a.remove();}catch(e){alert('download failed');}}
function spd(d){fetch('/mis/spd?d='+d,{cache:'no-store'}).then(poll);}
function gauge(){const v=Math.max(0,Math.min(0.5,M.outV*1.03)),f=v/0.5,a=Math.PI*(1-f);
 $('spArc').setAttribute('stroke-dasharray',(157*f).toFixed(1)+' 158');$('spNeedle').setAttribute('x2',(60+44*Math.cos(a)).toFixed(1));$('spNeedle').setAttribute('y2',(62-44*Math.sin(a)).toFixed(1));
 $('spNow').textContent=v.toFixed(2);$('spSet').textContent='set '+M.cruise+' ('+(M.adj>=0?'+':'')+M.adj+')';}
function render(){if(!M||!G)return;const st=M.st;gauge();
 chip('cR',M.rover,'Rover '+(M.rover?'OK':'--'));chip('cI',M.imu,'IMU '+(M.imu?'OK':'--'));chip('cL',M.lidar,'LiDAR '+(M.lidar?'OK':'--'));
 chip('cB',M.batt>11.3,'Battery '+(M.batt>0?M.batt.toFixed(1)+' V':'?'));
 {const t=M.tap||[0,0,0];chip('cT',t[0]>0,t[0]==2?'3 taps - starting in '+t[2]+' s':(t[0]?'Tap start: taps '+t[1]+'/3'+(t[4]?' (last '+t[4]+')':''):'Tap start: off'),t[0]==2?'rec':(t[0]?'ok':''));$('tapX').style.display=t[0]==2?'':'none';}
 chip('cG',M.gps,'GPS '+M.sats+' sat');chip('cLog',G.active,G.active?('REC '+G.file):'Log off',G.active?'rec':(G.err?'bad':''));
 $('state').textContent=M.state;$('state').style.color=[1,3,7,8,14,15,16].includes(st)?'#4cd07d':([2,6,10].includes(st)?'#4ea1ff':([9,12].includes(st)?'#e0b030':''));
 $('msg').textContent=M.msg||'';
 const q=M.q;$('qbox').style.display=q?'block':'none';$('qtext').textContent=q;
 let qb='';if(st==2)qb=btn('Turn RIGHT here','turn','g')+btn('Drive on 1 m','on1m')+btn('Manual','manual','o');
 if(st==10)qb=(M.l4q=='1'?btn('Yes - drive on slowly, look for the I wall','l4look','g'):'')+btn('Finish (save log)','finish','g')+btn('Manual','manual','o');const ihT='Continue I -> K -> H';if(M.ihask=='1'&&st==9)qb=btn(ihT,'ihgo','g')+btn('Manual','manual','o');$('qbtn').innerHTML=qb;
 let a='';if(st==0||st==13)a=btn('Start mission (leg 1)','start','g')+btn('Manual drive + log','manual','o')+btn('Record a manual drive (leg 4 / interlock)','record','o')+btn('Start open sea HERE','l2here','o')+btn('Start along Building K HERE','khere','o');
 if(st==1)a=btn('Turn RIGHT now','turn','g')+btn('Turn later (+1 m)','on1m')+btn('Take over manually','manual','o');
 if([3,4,7,8,9,14,15,16].includes(st))a=btn('Take over manually','manual','o');
 if(M.ihask=='1'&&(st==11||st==12))a=btn('Start I -> K -> H here (manual)','ihgo','g');if(st==12)a+=btn('Resume','resume','g')+btn('Manual','manual','o')+btn('Finish (save log)','finish','o');
 if(st==11)a=btn('Resume autonomous ('+M.prev+')','resume','g')+btn('Record a manual drive (leg 4 / interlock)','record','o')+btn('Start open sea HERE','l2here')+btn('Start along Building K HERE','khere')+btn('Finish (save log)','finish','o');
 $('actions').innerHTML=a;if(st==11)$('manBox').open=true;
 const l2=M.leg==2;$('dLab').textContent=l2?'open sea driven':(M.leg==4?'leg 4 driven':(M.leg==3?'leg 3 driven':'leg 1 driven'));$('dist').textContent=(l2?M.dist2:M.dist).toFixed(1)+' m';
 $('front').textContent=M.front>=9.9?'> 9 m':M.front.toFixed(2)+' m';$('xLab').textContent=l2?'heading error':'pillars';
 $('x3').textContent=l2?(M.err.toFixed(1)+' deg'):M.pillars;
 const done=(n)=>{const e=$('s'+n);e.className='step done';},now=n=>{$('s'+n).className='step now';};

 for(let i=1;i<=7;i++)$('s'+i).className='step';
 const tn=M.turnNo,legStep=[1,1,4,5,6][M.leg]||1;
 let k=0;if(st==1)k=1;else if(st==2)k=2;else if(st==3||st==4)k=tn==1?2:tn==8?3:tn==2?5:tn==3?6:legStep;
 else if(st==7)k=3;else if(st==8)k=4;else if(st==14)k=5;else if(st==15)k=6;else if(st==10)k=7;else if(st==13)k=8;
 for(let i=1;i<k&&i<=7;i++)done(i);if(k>=1&&k<=7)now(k);
 if(st==14||st==15)$(st==14?'t5':'t6').textContent='left wall '+(M.wallOk?M.wallD.toFixed(2)+' m (keep '+M.dSet.toFixed(2)+')':'NOT seen')+', '+M.dist.toFixed(1)+' m driven';
 $('t1').textContent=M.leg>=1&&st!=0?('wall '+(M.wallOk?M.wallD.toFixed(2)+' m (keep '+M.dSet.toFixed(2)+')':'not seen - gyro')+', pillars '+M.pillars+', turn at '+M.askAt+' m'):'Place the rover at the start, parallel to the B wall, wall on the LEFT. Press Start.';
 if(st==7)$('t3').textContent=M.msg;
 if(st==3&&k>=1&&k<=7)$('t'+k).textContent='now: '+M.tac+' | '+M.yaw+' -> '+M.tgt+' deg | cycles '+M.tCycles+', shifts '+M.shifts;
 $('live').textContent='yaw '+M.yaw+'  target '+M.tgt+'  error '+M.err+' deg  (trim learned '+M.learned+')\n'+
  'ahead: '+M.front.toFixed(2)+' m (LiDAR '+M.lidarF+')'+(M.slope?'  ON SLOPE '+M.pitch+' deg: ramp floor ignored':'')+'\n'+
  'open sea ref: '+['gyro (hold)','WALL BEHIND','WALL AHEAD','board','LEFT ROW '+M.refOff+' m (want '+M.set.rowoff+')','LEFT BUILDING '+M.refOff+' m (want '+M.set.bldoff+')'][M.ref||0]+(M.lat?' side '+M.lat+' deg':'')+'\n'+
  (M.link===0?'ROVER LINK LOST - waiting, goes on by itself\n':'')+'LiDAR near-point intensity (lowest) '+(M.nearInten==255?'-':M.nearInten)+(M.set.ninten?' (filter '+M.set.ninten+')':'')+'\n'+
  'turn structure: '+(M.sLock>=0?'LOCKED at '+M.sLock+' m (turn ~'+(M.sLock+M.set.spast).toFixed(1)+')':(M.cand?M.cand+' candidate(s)':'not seen yet'))+(M.anchor>=0?' | B gap end '+M.anchor+' m':'')+'\n'+
  (M.leg==4?'leg 4: '+['wall','walkway','RAILINGS'+(M.ramp?' + RAMP':''),'top of the ramp'][M.l4ph]+(M.ea?' | edge assist step '+M.ea:'')+'\n':'')+
  'speed set '+M.cruise+' (override '+(M.adj>=0?'+':'')+M.adj+')  LiDAR motion '+(M.motion<0?'?':M.motion+' m/s')+'  | turn: '+M.tac+'\n'+
  'leg 1: '+M.dist+' m, turn at '+M.askAt+' m | open sea: '+M.dist2+' m of '+M.set.l2+' | heap '+M.heap+' kB';
 $('lgInfo').textContent=(G.active?'recording '+G.file+', '+G.recs+' records ('+Math.round(G.recs/4)+' s)':'not recording')+' | '+G.usedKB+'/'+G.totalKB+' kB'+(G.err?' | '+G.err:'');
 let t='';G.files.forEach(f=>{t+='<tr><td>'+f[0]+'</td><td>'+f[1]+' kB</td><td>'+((G.active&&f[0]==G.file)?'(recording)':"<button class='o' style='padding:6px;margin:0' onclick=\"dl('"+f[0]+"')\">download</button>")+'</td></tr>';});$('files').innerHTML=t;
 $('lgStart').disabled=G.active;$('lgStop').disabled=!G.active||(st!=0&&st!=13&&st!=11&&st!=12);$('lgClr').disabled=G.active;
 if(T){const on=T.on;$('tmBar').style.display=on?'block':'none';if(on){$('tmAt').textContent=loc(T.at);$('tmLeft').textContent=T.left>0?hms(T.left):'starting';}
  $('tmClock').textContent='box clock: '+(T.src?loc(T.now)+' ('+['','phone time','GPS time'][T.src]+')':'not set yet (no GPS time - the phone clock is used when you set a time)')+' | '+(T.rdy?'rover, IMU, LiDAR ready':'NOT ready: '+T.why);
  $('tmSet').textContent=on?'Change start time':'Set start time';$('tmAbort').style.display=on?'':'none';$('tmMsg').textContent=T.msg;}
 if(!setDone){const s=M.set;$('eSpeed').value=s.speed;$('eT1').value=s.t1;$('eL2').value=s.l2;$('eEnd').value=s.end;$('eCrab').value=s.crab;$('eAuto').checked=!!s.auto;$('eL3').checked=!!s.l3;$('eWend').value=s.wend;$('eL4').checked=!!s.l4;$('eBside').value=s.bside;$('ePpast').value=s.ppast;$('eRows').checked=!!s.rows;$('eRowoff').value=s.rowoff;$('eBldoff').value=s.bldoff;$('eTrim').value=s.trim;$('eL4wall').value=s.l4wall;$('eL3wall').value=s.l3wall;$('eNinten').value=s.ninten;$('eKp').value=s.kp;$('eKi').value=s.ki;$('eKd').value=s.kd;$('eBoff').value=s.boff;$('eSpast').value=s.spast;$('eL4speed').value=s.l4speed;$('eClimbp').value=s.climbp;setDone=true;}
}
async function poll(){try{[M,G,T]=await Promise.all(['/mis/status','/log/status','/tmr/status'].map(u=>fetch(u,{cache:'no-store'}).then(r=>r.json())));chip('cN',1,'Page OK');render();
}catch(e){chip('cN',0,'Page: no box');}}
setInterval(poll,500);poll();
setInterval(()=>{if(M&&M.st!=0&&M.st!=13&&!document.hidden)fetch('/mis/alive',{cache:'no-store'}).catch(()=>{});},250);
$('stop').onclick=()=>{tmOff();cmd('stop');};$('tapX').onclick=()=>fetch('/mis/tapoff',{cache:'no-store'}).then(poll);
const p2=n=>String(n).padStart(2,'0');
function hms(s){return p2(Math.floor(s/3600))+':'+p2(Math.floor(s/60)%60)+':'+p2(s%60);}
function loc(e){const d=new Date(e*1000);return p2(d.getHours())+':'+p2(d.getMinutes())+':'+p2(d.getSeconds());}
function tmIn(m){$('tmTime').value=loc(Math.floor(Date.now()/1000)+m*60);}
function tmOff(){fetch('/tmr/off',{cache:'no-store'}).then(poll);}
$('tmSet').onclick=()=>{const v=$('tmTime').value;if(!v){$('tmMsg').textContent='choose a time first';return;}const a=v.split(':'),d=new Date();d.setHours(+a[0],+a[1],+(a[2]||0),0);
 fetch('/tmr/set?at='+Math.floor(d.getTime()/1000)+'&tz='+(-d.getTimezoneOffset())+'&now='+Math.floor(Date.now()/1000),{cache:'no-store'}).then(poll);};
$('tmAbort').onclick=tmOff;
$('lgStart').onclick=()=>fetch('/log/start').then(poll);$('lgStop').onclick=()=>fetch('/log/stop').then(poll);$('lgMark').onclick=()=>fetch('/log/mark').then(poll);
$('lgClr').onclick=()=>{if(confirm('Delete ALL logs on the box? Download them first!'))fetch('/log/clear').then(poll);};
$('eSave').onclick=()=>fetch('/mis/set?speed='+$('eSpeed').value+'&t1='+$('eT1').value+'&l2='+$('eL2').value+'&end='+$('eEnd').value+'&crab='+$('eCrab').value+'&auto='+($('eAuto').checked?1:0)+'&l3='+($('eL3').checked?1:0)+'&wend='+$('eWend').value+'&l4='+($('eL4').checked?1:0)+'&bside='+$('eBside').value+'&ppast='+$('ePpast').value+'&rows='+($('eRows').checked?1:0)+'&rowoff='+$('eRowoff').value+'&bldoff='+$('eBldoff').value+'&trim='+$('eTrim').value+'&l4wall='+$('eL4wall').value+'&l3wall='+$('eL3wall').value+'&ninten='+$('eNinten').value+'&kp='+$('eKp').value+'&ki='+$('eKi').value+'&kd='+$('eKd').value+'&boff='+$('eBoff').value+'&spast='+$('eSpast').value+'&l4speed='+$('eL4speed').value+'&climbp='+$('eClimbp').value).then(()=>{setDone=false;poll();});
function drv(l,r){seq++;fetch('/drive?l='+l+'&r='+r+'&id='+PID+'&n='+seq,{cache:'no-store'}).catch(()=>{});}
document.querySelectorAll('.pad button').forEach(b=>{const l=b.dataset.l,r=b.dataset.r;
 const start=e=>{e.preventDefault();clearInterval(holdT);drv(l,r);holdT=setInterval(()=>drv(l,r),150);};
 const end=e=>{if(holdT){clearInterval(holdT);holdT=null;drv(0,0);}};
 b.addEventListener('contextmenu',e=>e.preventDefault());b.addEventListener('pointerdown',start);['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,end));});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&holdT){clearInterval(holdT);holdT=null;drv(0,0);}if(document.hidden&&climbT){clearInterval(climbT);climbT=null;}});
let climbT=null;{const c=$('climb');const cs=e=>{e.preventDefault();clearInterval(climbT);fetch('/mis/climb',{cache:'no-store'}).catch(()=>{});climbT=setInterval(()=>fetch('/mis/climb',{cache:'no-store'}).catch(()=>{}),150);};
 const ce=()=>{if(climbT){clearInterval(climbT);climbT=null;}};c.addEventListener('contextmenu',e=>e.preventDefault());c.addEventListener('pointerdown',cs);['pointerup','pointerleave','pointercancel'].forEach(ev=>c.addEventListener(ev,ce));}
</script></body></html>)rawpage";
