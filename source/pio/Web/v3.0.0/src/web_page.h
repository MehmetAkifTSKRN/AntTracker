#pragma once
#include <Arduino.h>

// Single-page web UI served at http://10.0.0.2/
static const char WEB_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Antenna Tracker</title>
<style>
:root{--bg:#0f1418;--card:#182028;--line:#2a3540;--fg:#e6edf3;--mut:#8b98a5;--acc:#3fa7ff;--ok:#3fb950;--bad:#f85149;--warn:#d29922}
*{box-sizing:border-box}body{margin:0;font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--fg)}
header{display:flex;align-items:center;gap:12px;padding:10px 14px;background:var(--card);border-bottom:1px solid var(--line);position:sticky;top:0;z-index:2}
header h1{font-size:17px;margin:0;flex:1}nav{display:flex;gap:4px;flex-wrap:wrap}
nav button{background:none;border:1px solid var(--line);color:var(--mut);padding:6px 12px;border-radius:6px;cursor:pointer}
nav button.on{color:var(--fg);border-color:var(--acc)}
main{max-width:980px;margin:0 auto;padding:14px}
.card{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px 14px;margin-bottom:14px}
.card h2{font-size:15px;margin:0 0 10px;color:var(--acc)}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:8px 16px}
.kv{display:flex;justify-content:space-between;border-bottom:1px dashed var(--line);padding:3px 0}
.kv span:first-child{color:var(--mut)}
.f{display:flex;flex-direction:column;gap:3px}.f label{color:var(--mut);font-size:13px}
.f small{color:var(--mut);font-size:12px}
input,select{background:#0b1015;color:var(--fg);border:1px solid var(--line);border-radius:5px;padding:6px 8px;font:inherit;width:100%}
input[type=checkbox]{width:auto;transform:scale(1.3);margin:6px 0}
input[type=range]{padding:0}
.btn{background:var(--acc);color:#001;border:0;border-radius:6px;padding:8px 14px;font-weight:600;cursor:pointer;margin:3px}
.btn.sec{background:#2a3540;color:var(--fg)}.btn.red{background:var(--bad);color:#fff}
.pill{display:inline-block;padding:1px 8px;border-radius:10px;font-size:12px;font-weight:600}
.ok{background:#12361d;color:var(--ok)}.bad{background:#3d1416;color:var(--bad)}.wn{background:#3a2c0b;color:var(--warn)}
.r{color:var(--warn);font-size:11px;margin-left:4px}
#msg{position:fixed;bottom:14px;left:50%;transform:translateX(-50%);background:#222c36;border:1px solid var(--acc);padding:8px 14px;border-radius:6px;display:none;z-index:3}
.hide{display:none}.note{color:var(--mut);font-size:13px;margin:6px 0}
canvas{max-width:100%;background:#0b1015;border-radius:8px}
code{background:#0b1015;padding:1px 5px;border-radius:4px}
</style></head><body>
<header><h1>Antenna Tracker</h1>
<nav><button data-t="status" class="on">Status</button><button data-t="settings">Settings</button><button data-t="actions">Actions</button><button data-t="update">Firmware</button></nav></header>
<main>
<section id="t-status">
 <div class="card"><h2>Link</h2><div class="grid" id="st-link"></div></div>
 <div class="card"><h2>Tracking</h2>
  <div style="display:flex;gap:16px;flex-wrap:wrap;align-items:flex-start">
   <canvas id="dial" width="260" height="260"></canvas>
   <div class="grid" id="st-track" style="flex:1;min-width:240px"></div>
  </div>
  <p class="note">Blue = raw telemetry bearing, green = predicted / commanded bearing.</p>
 </div>
 <div class="card"><h2>Aircraft</h2><div class="grid" id="st-craft"></div></div>
</section>

<section id="t-settings" class="hide">
 <div id="forms"></div>
 <div class="card"><button class="btn" onclick="save(false)">Save</button><button class="btn sec" onclick="save(true)">Save &amp; reboot</button>
 <button class="btn sec" onclick="loadSettings()">Reload</button>
 <p class="note"><span class="r">R</span> = takes effect after reboot. Everything else applies immediately.</p></div>
</section>

<section id="t-actions" class="hide">
 <div class="card"><h2>Home</h2>
  <button class="btn" onclick="act('sethome')">Set Home</button>
  <button class="btn sec" onclick="act('restorehome')">Restore last home</button>
  <button class="btn sec" onclick="act('clearhome')">Clear home</button>
  <p class="note">Set Home does the same as the physical Set button. With heading source "FC compass", point the aircraft nose the way the antenna faces at rest first.</p></div>
 <div class="card"><h2>Motors</h2>
  <button class="btn sec" onclick="act('testmotors')">Run motor test</button>
  <div class="grid" style="margin-top:10px">
   <div class="f"><label>Jog azimuth (servo frame) <b id="jaz">90</b>&deg;</label><input type="range" id="jogaz" min="0" max="180" step="0.5" value="90" oninput="jog()"></div>
   <div class="f"><label>Jog elevation <b id="jel">0</b>&deg;</label><input type="range" id="jogel" min="0" max="180" step="0.5" value="0" oninput="jog()"></div>
  </div>
  <p class="note">Jogging pauses tracking for 15&nbsp;s. Use it to find the PWM limits: when the antenna sits exactly at 0&deg;/180&deg;, adjust the min/max &micro;s in Settings &gt; Motors.</p>
  <div id="stepper" class="hide"><button class="btn sec" onmousedown="act('adjust_on')" onmouseup="act('adjust_off')" ontouchstart="act('adjust_on')" ontouchend="act('adjust_off')">Hold: adjust azimuth</button><button class="btn" onclick="act('midfront')">Set mid-front</button></div>
 </div>
 <div class="card"><h2>ELRS Backpack</h2>
  <p class="note" id="bpinfo"></p>
  <p class="note"><b>Easiest - change nothing on backpack or ground station:</b> Settings &gt; <i>Join ELRS backpack WiFi</i> &gt; tick <i>Join the backpack's own WiFi</i>, Save &amp; reboot. The tracker joins "ExpressLRS TX Backpack ..." (address 10.0.0.250) and keeps tracking even while QGC / Mission Planner talk to the backpack directly. Power the tracker before connecting the phone/PC to the backpack, or reconnect the phone/PC WiFi once.</p>
  <p class="note"><b>Betaflight / iNav (CRSF):</b> keep backpack <i>Telemetry = ESPNOW</i>, set the binding phrase here. Nothing else to do.<br>
  <b>ArduPilot (MAVLink):</b> set backpack <i>Telemetry = WiFi</i> and open its web page: set <i>Home network</i> to this tracker's SSID (open network, no password). It joins this WiFi and gets <code>10.0.0.3</code> or above; the tracker itself is <code>10.0.0.2</code>. When the backpack is not joined it runs its own WiFi at <code>10.0.0.1</code> as usual. Medium "ELRS Backpack" listens to ESPNOW and WiFi at the same time and detects CRSF vs MAVLink per packet.<br>
  <b>Ground station too:</b> on the backpack page set <i>MAVLink send port</i> to <code>14560</code>; here set <i>UDP listen port</i> 14560 and enable <i>GCS relay</i>. Phones/PCs joined to this WiFi then get MAVLink on 14550 (QGC / Mission Planner), and their commands are forwarded to the aircraft.</p>
  <a class="btn sec" href="/backpack" target="_blank">Open backpack web page</a></div>
 <div class="card"><h2>System</h2>
  <button class="btn sec" onclick="exportCfg()">Export settings</button>
  <label class="btn sec">Import settings<input type="file" accept=".json" class="hide" onchange="importCfg(this)"></label>
  <button class="btn sec" onclick="act('reboot')">Reboot</button>
  <button class="btn red" onclick="if(confirm('Reset ALL settings to defaults?'))act('factory')">Factory reset</button>
  <p class="note" id="sysinfo"></p></div>
</section>

<section id="t-update" class="hide">
 <div class="card"><h2>Firmware update (OTA)</h2>
  <p class="note">Build with PlatformIO, then upload <code>.pio/build/&lt;env&gt;/firmware.bin</code>. Settings are kept.</p>
  <input type="file" id="fw" accept=".bin"><br><br>
  <button class="btn" onclick="ota()">Upload</button> <span id="otap"></span></div>
</section>
</main>
<div id="msg"></div>
<script>
const $=s=>document.querySelector(s);
function toast(t,ms=3000){const m=$('#msg');m.textContent=t;m.style.display='block';clearTimeout(m._t);m._t=setTimeout(()=>m.style.display='none',ms)}
document.querySelectorAll('nav button').forEach(b=>b.onclick=()=>{document.querySelectorAll('nav button').forEach(x=>x.classList.toggle('on',x==b));
 document.querySelectorAll('main>section').forEach(s=>s.classList.toggle('hide',s.id!='t-'+b.dataset.t));if(b.dataset.t=='settings'&&!loaded)loadSettings()});

// ------------------------------------------------------------------ settings schema
const MED=[[6,'ELRS Backpack (ESPNOW + WiFi, auto)'],[5,'ESPNOW only'],[2,'WiFi UDP'],[1,'UART (serial)'],[3,'Bluetooth Classic (build flag)'],[4,'BLE (build flag)']];
const PRO=[[0,'Auto detect'],[1,'MAVLink'],[9,'CRSF'],[3,'FrSky S.Port'],[4,'FrSky F.Port 1'],[5,'FrSky F.Port 2'],[6,'LTM'],[8,'NMEA GPS']];
const HS=[[1,'1 - FC GPS (walk craft 10 m ahead)'],[2,'2 - FC compass (point craft nose)'],[3,'3 - Tracker compass'],[4,'4 - Tracker GPS + compass (moving home)']];
const S=[
['Telemetry input',[
 ['medium','Input medium','sel',MED,1],['protocol','Protocol','sel',PRO,1,'Auto works for every packet medium. For UART, pick one if auto fails.'],
 ['elrs_phrase','ELRS binding phrase','txt',0,1,'Same phrase as your TX. Leave empty to use the UID below.'],
 ['elrs_uid','ELRS UID (6 numbers)','txt',0,1,'From ExpressLRS Configurator, six numbers separated by commas'],
 ['udp_port','UDP listen port','num',0,1,'14550 = backpack default send port'],
 ['gcs_relay','GCS relay','chk',0,1,'Relay backpack MAVLink to apps on this WiFi (see Actions > ELRS Backpack)'],
 ['gcs_port','GCS port','num',0,1],['bp_uplink_port','Backpack MAVLink listen port','num',0,1],
 ['uart_baud','UART baud (0 = protocol default)','num',0,1],['uart_invert','UART invert (FrSky S.Port)','chk',0,1],
 ['mav_fix_min','MAVLink min GPS fix type','num',0,0,'3 = 3D fix'],['data_streams','Request MAVLink data streams','chk'],['qlrs','QLRS MAVLink variant','chk'],
 ['telem_timeout_s','Telemetry timeout (s)','num'],
 ['bt_name','Bluetooth slave name','txt',0,1],['bt_master','Bluetooth master mode','chk',0,1],['ble_name','BLE server name','txt',0,1]]],
['Join ELRS backpack WiFi (no changes on backpack or GCS)',[
 ['bp_join','Join the backpack\'s own WiFi','chk',0,1,'Tracker connects to "ExpressLRS TX Backpack ..." as a client. Use with input medium "ELRS Backpack". The tracker\'s own WiFi then moves to 10.0.1.2'],
 ['bp_ssid','Backpack WiFi name','txt',0,1,'Empty = find it automatically'],
 ['bp_pass','Backpack WiFi password','txt',0,1,'Backpack default: expresslrs'],
 ['bp_sniff','Keep tracking while a GCS is connected','chk',0,1,'Passively decodes backpack-to-GCS packets with the known WiFi password. Power the tracker before connecting the phone/PC, or reconnect the phone/PC WiFi once'],
 ['bp_static_ip','Tracker address on backpack WiFi','txt',0,1,'Empty = DHCP. Default 10.0.0.250']]],
['Home & heading',[
 ['heading_source','Heading source','sel',HS,1],['set_home_on_arm','Set home when armed','chk'],
 ['home_decay_s','Restore home after power loss within (s)','num'],['min_dist','Min distance to track (m)','num'],
 ['close_damp','Damp elevation near home','chk'],
 ['compass_type','Tracker compass','sel',[[0,'QMC5883L'],[1,'HMC5883L']],1],['declination','Magnetic declination (deg)','num'],
 ['compass_align','Compass alignment (0-8)','num'],['boxgps_baud','Tracker GPS baud','num',0,1]]],
['Motors',[
 ['az360','360 deg azimuth servo','chk',0,0,'Off = 180/180 servo pair with flip-over'],['rev_az','Reverse azimuth','chk'],['rev_el','Reverse elevation','chk'],
 ['min_az','Min azimuth (deg)','num'],['max_az','Max azimuth (deg)','num'],['min_el','Min elevation (deg)','num'],['max_el','Max elevation (deg)','num'],
 ['az_min_us','Azimuth PWM at 0 deg (us)','num'],['az_max_us','Azimuth PWM at max (us)','num'],
 ['el_min_us','Elevation PWM at 0 deg (us)','num'],['el_max_us','Elevation PWM at 180 deg (us)','num'],
 ['az_mid_front','Azimuth mid-front (deg)','num',0,0,'Servo angle that points straight ahead'],['el_start','Elevation at start (deg)','num'],
 ['servo_speed','Servo speed limit (100 = original, 0 = no limit)','num'],['test_motors','Motor test sweep at boot','chk'],
 ['st_steps_rev','Stepper steps / rev','num',0,1],['st_speed','Stepper speed','num'],['st_accel','Stepper accel','num']]],
['Prediction / smoothing',[
 ['pred_enable','Predict position between packets','chk'],
 ['pred_alpha','Position gain alpha (0.05-1)','num',0,0,'Higher = follows each fix more tightly'],
 ['pred_beta','Velocity gain beta (0-1)','num'],['pred_vel_trust','Trust telemetry velocity (0-1)','num'],
 ['pred_max_ms','Max extrapolation (ms)','num',0,0,'Hold after this long without a new fix'],
 ['out_hz','Motor update rate (Hz)','num'],['deadband_deg','Deadband (deg)','num'],['flip_hyst','Flip hysteresis (deg)','num']]],
['WiFi',[
 ['ap_ssid','Tracker WiFi name (AP)','txt',0,1],['ap_pw','Tracker WiFi password','txt',0,1,'Empty = open network (default). Otherwise 8+ characters'],
 ['ap_channel','AP channel','num',0,1,'Keep 1 for ESPNOW with the backpack'],['hostname','Hostname','txt',0,1],
 ['sta_enable','Also join another WiFi (STA)','chk',0,1,'The AP then follows that network\'s channel; ESPNOW may stop working'],
 ['sta_ssid','STA SSID','txt',0,1],['sta_pw','STA password','txt',0,1]]],
['Pins (-1 = unused)',[
 ['az_pin','Azimuth servo','num',0,1],['el_pin','Elevation servo','num',0,1],['set_pin','Set-home button','num',0,1],['led_pin','Status LED','num',0,1],
 ['in_rx','Telemetry UART RX','num',0,1],['in_tx','Telemetry UART TX','num',0,1],['sda_pin','I2C SDA','num',0,1],['scl_pin','I2C SCL','num',0,1],
 ['up_pin','Display button','num',0,1],['dn_pin','Button 2','num',0,1],['boxgps_rx','Tracker GPS RX','num',0,1],['boxgps_tx','Tracker GPS TX','num',0,1],
 ['adj_pin','Stepper adjust button','num',0,1],['az_pulse_pin','Az stepper pulse','num',0,1],['az_dir_pin','Az stepper dir','num',0,1],
 ['el_pulse_pin','El stepper pulse','num',0,1],['el_dir_pin','El stepper dir','num',0,1]]]];
let cfg={},loaded=false;
function buildForms(){let h='';for(const [g,fs] of S){h+=`<div class="card"><h2>${g}</h2><div class="grid">`;
 for(const [k,l,t,o,r,help] of fs){const R=r?'<span class="r">R</span>':'';let inp;
  if(t=='sel')inp=`<select id="c_${k}">${o.map(x=>`<option value="${x[0]}">${x[1]}</option>`).join('')}</select>`;
  else if(t=='chk')inp=`<input type="checkbox" id="c_${k}">`;
  else if(t=='num')inp=`<input type="number" step="any" id="c_${k}">`;
  else inp=`<input type="text" id="c_${k}" autocomplete="off">`;
  h+=`<div class="f"><label>${l}${R}</label>${inp}${help?`<small>${help}</small>`:''}</div>`}
 h+='</div></div>'}$('#forms').innerHTML=h}
async function loadSettings(){const r=await fetch('/api/settings');cfg=await r.json();loaded=true;
 for(const [g,fs] of S)for(const [k,,t] of fs){const e=$('#c_'+k);if(!e||cfg[k]===undefined)continue;if(t=='chk')e.checked=!!cfg[k];else e.value=cfg[k]}
 $('#jogaz').max=cfg.az360?360:180}
function collect(){const o={};for(const [g,fs] of S)for(const [k,,t] of fs){const e=$('#c_'+k);if(!e)continue;
 if(t=='chk')o[k]=e.checked;else if(t=='num'||t=='sel')o[k]=Number(e.value);else o[k]=e.value}return o}
// Where the page will be after a reboot: "Join backpack WiFi" moves the tracker's own WiFi to 10.0.1.2
function addrFor(c){const h=location.hostname;if(h!='10.0.0.2'&&h!='10.0.1.2')return h;
 return (c.bp_join&&(c.medium==6||c.medium==2))?'10.0.1.2':'10.0.0.2'}
let goTo=null;
async function save(reboot){const c=collect();const r=await fetch('/api/settings',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(c)});
 const j=await r.json();if(!j.ok){toast('Error: '+j.error,6000);return}
 if(reboot){goTo=addrFor(c);await act('reboot');return}
 toast(j.reboot?'Saved. Some changes need a reboot.':'Saved and applied.');loadSettings()}
async function act(a,extra=''){const r=await fetch('/api/action?do='+a+extra,{method:'POST'});const j=await r.json().catch(()=>({msg:'ok'}));
 if(a!='jog'&&a.indexOf('adjust')<0)toast(j.msg||'ok');if(a=='reboot'||a=='factory'){
  const t=a=='factory'?'10.0.0.2':(goTo||(loaded?addrFor(cfg):location.hostname));
  if(t!=location.hostname)toast('Rebooting. The tracker will be at http://'+t+' - this page goes there automatically.',9000);
  setTimeout(()=>{if(t!=location.hostname)location.href='http://'+t+'/';else location.reload()},9000)}
 return j}
let jt=0;function jog(){$('#jaz').textContent=$('#jogaz').value;$('#jel').textContent=$('#jogel').value;
 const n=Date.now();if(n-jt<80)return;jt=n;act('jog',`&az=${$('#jogaz').value}&el=${$('#jogel').value}`)}
async function exportCfg(){const r=await fetch('/api/settings');const b=new Blob([await r.text()],{type:'application/json'});
 const a=document.createElement('a');a.href=URL.createObjectURL(b);a.download='tracker-settings.json';a.click()}
async function importCfg(i){const t=await i.files[0].text();const r=await fetch('/api/settings',{method:'POST',headers:{'Content-Type':'application/json'},body:t});
 const j=await r.json();toast(j.ok?'Imported. Reboot to apply all.':'Error: '+j.error,5000);loadSettings()}
function ota(){const f=$('#fw').files[0];if(!f)return;const fd=new FormData();fd.append('firmware',f,f.name);
 const x=new XMLHttpRequest();x.upload.onprogress=e=>$('#otap').textContent=Math.round(e.loaded*100/e.total)+'%';
 x.onload=()=>{$('#otap').textContent=x.responseText;setTimeout(()=>location.reload(),8000)};x.open('POST','/update');x.send(fd)}

// ------------------------------------------------------------------ status
const yes=(v,t='yes',f='no')=>`<span class="pill ${v?'ok':'bad'}">${v?t:f}</span>`;
const kv=(k,v)=>`<div class="kv"><span>${k}</span><span>${v}</span></div>`;
const SRC=['-','UART','WiFi UDP','ESPNOW','BT','BLE','WiFi decoded'];const PH=['startup','set mid-front','set home','tracking'];
function dial(s){const c=$('#dial'),x=c.getContext('2d'),W=c.width,R=W/2-14,cx=W/2,cy=W/2;x.clearRect(0,0,W,W);
 x.strokeStyle='#2a3540';x.lineWidth=1;for(const r of [R,R*2/3,R/3]){x.beginPath();x.arc(cx,cy,r,0,7);x.stroke()}
 x.fillStyle='#8b98a5';x.font='12px sans-serif';x.textAlign='center';x.fillText('N',cx,12);x.fillText('S',cx,W-2);x.fillText('E',W-6,cy+4);x.fillText('W',6,cy+4);
 const nd=(az,el,col,w)=>{const a=(az-90)*Math.PI/180,r=R*(1-Math.max(0,Math.min(90,el))/90);x.strokeStyle=col;x.lineWidth=w;x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+r*Math.cos(a),cy+r*Math.sin(a));x.stroke()};
 if(s.home_set){const h=(s.hom_hdg-90)*Math.PI/180;x.strokeStyle='#d29922';x.setLineDash([4,4]);x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+R*Math.cos(h),cy+R*Math.sin(h));x.stroke();x.setLineDash([]);
  nd(s.raw_az,s.raw_el,'#3fa7ff',2);nd(s.out_az,s.out_el,'#3fb950',4)}}
async function poll(){try{const r=await fetch('/api/status');const s=await r.json();
 $('#st-link').innerHTML=kv('Medium',s.medium)+kv('Protocol (seen)',s.proto_seen+' / '+SRC[s.source||0])+kv('Telemetry',yes(s.telem,'good','none'))+
  kv('Packets / fixes',s.packets+' / '+s.fixes)+kv('ESPNOW',yes(s.espnow,'on','off')+' '+s.cnt_espnow)+kv('UDP',yes(s.udp,'on','off')+' '+s.cnt_udp)+
  kv('Backpack IP',s.backpack_ip!='0.0.0.0'?`<a href="/backpack" target="_blank">${s.backpack_ip}</a> (${s.backpack_age}s)`:'-')+
  kv('GCS relay',s.relay?`up ${s.relay_down} / down ${s.relay_up}`:'off')+kv('WiFi ch / clients',s.wifi_ch+' / '+s.ap_clients)+(s.sta_ip?kv('STA IP',s.sta_ip):'')+kv('MAVLink heartbeat',yes(s.mav_hb))+
  (s.bpj?kv('Backpack WiFi',`${s.bpj_state}${s.bpj_ssid?' "'+s.bpj_ssid+'"':''}${s.bpj_ip?' as '+s.bpj_ip+' ('+s.bpj_rssi+' dBm)':''}`)+
   kv('GCS decode',!s.bpj_sniff?'off':`${s.bpj_keys} key(s), ${s.bpj_dec} pkts`+(s.bpj_nokey?' <span class="pill wn">GCS connected before tracker: reconnect its WiFi</span>':'')+
     (s.bpj_micfail?' <span class="pill bad">handshake check failed - wrong password?</span>':'')+(s.bpj_unsup?' <span class="pill bad">unsupported WiFi security</span>':'')):'');
 $('#st-track').innerHTML=kv('Phase',PH[s.phase]||s.phase)+kv('Home',yes(s.home_set,'set','not set'))+kv('Home hdg',s.hom_hdg.toFixed(1)+'&deg;')+
  kv('Distance',s.dist.toFixed(1)+' m')+kv('Raw az / el',s.raw_az.toFixed(1)+' / '+s.raw_el.toFixed(1))+kv('Predicted az / el',s.out_az.toFixed(1)+' / '+s.out_el.toFixed(1))+
  kv('Velocity E/N/U',s.ve.toFixed(1)+' / '+s.vn.toFixed(1)+' / '+s.vu.toFixed(1)+' m/s')+kv('Last fix age',s.fix_age+' ms')+kv('Servo az / el',s.motor_az.toFixed(1)+' / '+s.motor_el.toFixed(1));
 $('#st-craft').innerHTML=kv('GPS',yes(s.gps,'fresh','stale')+' '+yes(s.fix,'fix','no fix'))+kv('Sats',s.sats)+kv('Lat / Lon',s.lat.toFixed(6)+' / '+s.lon.toFixed(6))+
  kv('Alt above home',s.alt_ag.toFixed(1)+' m')+kv('Heading',s.hdg.toFixed(0)+'&deg; '+yes(s.hdg_ok,'ok','?'))+kv('Speed / climb',s.gspd.toFixed(1)+' / '+s.climb.toFixed(1)+' m/s')+
  kv('Battery',s.bat_v.toFixed(2)+' V  '+s.bat_a.toFixed(1)+' A  '+s.bat_mah.toFixed(0)+' mAh')+kv('Armed',yes(s.armed))+kv('RSSI / LQ',s.rssi);
 $('#bpinfo').innerHTML=s.backpack_ip!='0.0.0.0'?`Backpack seen at <b>${s.backpack_ip}</b>, ${s.backpack_age}s ago.`:'No backpack WiFi traffic seen yet.';
 $('#sysinfo').textContent=`v${s.ver} | uptime ${Math.round(s.uptime/60)} min | free heap ${s.heap} B`;
 $('#stepper').classList.toggle('hide',!s.steppers);dial(s)}catch(e){} setTimeout(poll,500)}
buildForms();poll();
$('#c_bp_join').addEventListener('change',e=>{if(e.target.checked)alert('In this mode the tracker joins the ELRS backpack\'s WiFi, and its own WiFi "AAT-Tracker" moves to http://10.0.1.2 (also reachable at http://10.0.0.250 from the backpack\'s WiFi). After Save & reboot this page will take you there.')});
</script></body></html>)HTML";
