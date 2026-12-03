import { Twin3D, WORLDS } from "./twin3d.js?v=10";
import { missionState, gasState, fallState, isFresh } from "./ui-state.js?v=10";

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const twin = new Twin3D($("twin3d"));
const stamps = Object.create(null);
const data = { speed:null, mission:"", gas:null, gasAlarm:false, gauge:null, thermal:null, temperature:null, fall:null };
const events = [];
let world = Object.hasOwn(WORLDS, params.get("world")) ? params.get("world") : "unity";
let ros = null, topics = [], retryTimer = null, connected = false, connectionGeneration = 0;
let demoMode = params.get("demo") === "1";
const mark = (key) => { stamps[key] = performance.now(); };
const fresh = (key) => isFresh(stamps[key], performance.now());
const setText = (id, value) => { $(id).textContent = value; };
const timestamp = () => new Intl.DateTimeFormat("ko-KR", { timeZone:"Asia/Seoul", hour:"2-digit", minute:"2-digit", second:"2-digit", hour12:false }).format(new Date());
const worldLabel = () => $("world-select").selectedOptions[0].textContent;
function chip(id, label, tone) { setText(id,label); $(id).className = `status-chip ${tone === "ok" ? "" : tone}`; }
function addEvent(message, tone = "info", key = message) {
  if (events[0]?.key === key) return;
  events.unshift({ message, tone, key, time:timestamp() });
  if (events.length > 50) events.length = 50;
  const list = $("event-list"); list.replaceChildren();
  for (const event of events.slice(0, 6)) {
    const item = document.createElement("li"); item.className = `event-item ${event.tone}`;
    const dot = document.createElement("span"); dot.className = "status-dot";
    const text = document.createElement("span"); text.className = "event-message"; text.textContent = event.message;
    const time = document.createElement("time"); time.className = "event-time"; time.textContent = event.time;
    item.append(dot,text,time); list.append(item);
  }
  setText("event-count", String(events.length));
}
$("btn-clear-events").addEventListener("click", () => {
  events.length = 0; $("event-list").replaceChildren();
  const li = document.createElement("li"); li.className = "empty-events"; li.textContent = "수신된 이벤트가 없습니다."; $("event-list").append(li); setText("event-count","0");
});
$("world-select").value = world;
twin.setWorld(world); setText("map-world",worldLabel());
$("world-select").addEventListener("change", () => {
  world = $("world-select").value; twin.setWorld(world); syncThermalTopic();
  setText("map-world",worldLabel());
  const url = new URL(location.href); url.searchParams.set("world",world); history.replaceState(null,"",url);
  if (demoMode) demo.reset();
  addEvent(`${worldLabel()} 지도로 전환했습니다`);
});
$("btn-follow").addEventListener("click", () => {
  twin.follow = !twin.follow; $("btn-follow").classList.toggle("active",twin.follow); $("btn-follow").setAttribute("aria-pressed",String(twin.follow));
});
$("btn-reset").addEventListener("click", () => { twin.follow=false; $("btn-follow").classList.remove("active"); $("btn-follow").setAttribute("aria-pressed","false"); twin.resetView(); });
$("btn-clear").addEventListener("click", () => twin.clearTrail());
for (const link of document.querySelectorAll(".nav-link")) link.addEventListener("click", () => {
  for (const item of document.querySelectorAll(".nav-link")) { item.classList.remove("active"); item.removeAttribute("aria-current"); }
  link.classList.add("active"); link.setAttribute("aria-current","page");
});
function quatToRpy(q) {
  return { roll:Math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y)), pitch:Math.asin(Math.max(-1,Math.min(1,2*(q.w*q.y-q.z*q.x)))), yaw:Math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)) };
}
function onOdom(p,q,vx) {
  if (![p.x,p.y,p.z,q.x,q.y,q.z,q.w,vx].every(Number.isFinite)) return;
  mark("odom"); data.speed = vx;
  const rpy = quatToRpy(q), deg = (x) => (x*180/Math.PI).toFixed(1);
  setText("pose",`${p.x.toFixed(2)} · ${p.y.toFixed(2)} · ${p.z.toFixed(2)}`);
  setText("rpy",`${deg(rpy.roll)}° · ${deg(rpy.pitch)}° · ${deg(rpy.yaw)}°`);
  setText("speed-value",Math.abs(vx).toFixed(2)); setText("twist",`${vx.toFixed(2)} m/s`);
  twin.setPose(p.x,p.y,p.z,rpy.yaw); twin.setSpeed(vx);
}
function onMission(status) {
  if (typeof status !== "string") return;
  mark("mission"); const state = missionState(status);
  if (data.mission !== status) addEvent(`${state.title} · ${state.detail}`,"info",`mission:${status}`);
  data.mission = status; setText("mission",status); setText("mission-title",state.title); setText("mission-caption",state.detail);
  twin.setGaugeReading(/^(inspect:|dwell:|read:)/i.test(status));
  if (state.complete) setText("rth","복귀 완료"); else if (state.returning) setText("rth","복귀 중"); else setText("rth","복귀 미진행");
}
function onGoal(kind,p) {
  if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) return;
  // Empty frame_id goals are filtered by the subscriber below.
  twin.setGoal(kind,p.x,p.y);
  if (kind === "patrol") { mark("goal"); setText("goal",`${p.x.toFixed(1)} · ${p.y.toFixed(1)}`); }
  if (kind === "rth") { mark("rth"); setText("rth","출발 지점으로 복귀 중"); }
}
function onThermal(alert, temperature) {
  if (typeof alert !== "boolean") return;
  mark("thermal");
  if (data.thermal !== alert) addEvent(alert ? "열화상 과열 경보가 수신되었습니다" : "열화상 알람 정상 상태 수신",alert ? "danger" : "info",`thermal:${alert}`);
  data.thermal = alert;
  if (Number.isFinite(temperature)) data.temperature = temperature;
  setText("thermal",`${alert ? "과열 경보" : "정상"}${Number.isFinite(data.temperature) ? ` · ${data.temperature.toFixed(1)} °C` : ""}`);
  $("thermal").style.color = alert ? "var(--danger)" : "var(--ok)"; twin.setThermalAlert(alert);
}
function setGas(value) {
  if (!Number.isFinite(value) || value < 0) return;
  const previous = gasState(data.gas,data.gasAlarm);
  mark("gas"); data.gas = value; const state = gasState(value,data.gasAlarm);
  setText("gas",value.toFixed(1)); chip("gas-level",state.label,state.tone);
  $("gas-bar").style.width = `${Math.min(100,value)}%`;
  $("gas-bar").style.background = state.tone === "danger" ? "var(--danger)" : state.tone === "warn" ? "#b97c20" : "var(--ok)";
  if (previous.tone !== state.tone) addEvent(`가스 ${state.label} · ${value.toFixed(1)} ppm`,state.tone === "ok" ? "info" : state.tone,`gas:${state.tone}`);
  twin.setGas(value);
}
function onFall(value) {
  const state = fallState(value); mark("fall");
  if (data.fall !== value) addEvent(`전도 감시 · ${state.title}`,state.tone === "neutral" || state.tone === "ok" ? "info" : state.tone,`fall:${value}`);
  data.fall = value; setText("fall-label",state.title); setText("fall-caption",state.detail);
  $("fall-label").style.color = state.tone === "danger" ? "var(--danger)" : state.tone === "warn" ? "var(--warn)" : "var(--text)";
}
function onInspection(raw) {
  let status; try { status = JSON.parse(raw); } catch { return; }
  if (!status || typeof status !== "object") return;
  if (status.gauge_valid && Number.isFinite(status.gauge_bar)) { mark("gauge"); data.gauge = status.gauge_bar; setText("gauge",status.gauge_bar.toFixed(1)); }
  if (status.thermal_valid && typeof status.thermal_alert === "boolean") onThermal(status.thermal_alert,status.temperature_c);
  if (status.gas_valid && typeof status.gas_alert === "boolean") { if (status.gas_alert && !data.gasAlarm) addEvent("가스 누적 노출 경보가 수신되었습니다","danger","gas:exposure"); data.gasAlarm = status.gas_alert; if (Number.isFinite(status.gas_ppm)) setGas(status.gas_ppm); }
}
function setConnection(text,tone) {
  setText("conn-badge",text); $("conn-badge").className = `badge ${tone}`;
}
function refreshFreshness() {
  const current = fresh("odom") && (connected || demoMode);
  const missionCurrent = fresh("mission") && (connected || demoMode);
  $("asset-dot").className = `status-dot${current ? "" : " muted"}`;
  $("map-location-dot").className = `status-dot${current ? "" : " muted"}`;
  $("telemetry-dot").className = `status-dot${current ? "" : " muted"}`;
  chip("map-status",demoMode ? "DEMO" : current ? "실시간 동기화" : connected ? "수신 대기" : "연결 대기",demoMode ? "warn" : current ? "ok" : "neutral");
  setText("last-update",current ? `${demoMode ? "데모 데이터" : "최근 위치 수신"} · ${Math.max(0,Math.floor((performance.now()-stamps.odom)/1000))}초 전` : "주행 데이터 수신 대기");
  setText("speed-caption",current ? (demoMode ? "미리보기 데이터" : Math.abs(data.speed) < .03 ? "정지 상태" : "주행 데이터 수신 중") : "주행 데이터 수신 대기");
  if (!current) { setText("speed-value","—"); setText("twist","—"); setText("pose","—"); setText("rpy","—"); twin.setSpeed(0); }
  if (!missionCurrent) { setText("mission-title","수신 대기"); setText("mission-caption","경유점 정보를 기다리고 있습니다"); setText("mission","—"); setText("rth","수신 대기"); }
  if (fresh("rth")) setText("rth","출발 지점으로 복귀 중");
  if (!fresh("goal")) setText("goal","—");
  if (!fresh("gas") || (!connected && !demoMode)) { setText("gas","—"); chip("gas-level","수신 대기","neutral"); $("gas-bar").style.width="0"; }
  if (!fresh("gauge") || (!connected && !demoMode)) setText("gauge","—");
  if (!fresh("thermal") || (!connected && !demoMode)) { setText("thermal","수신 대기"); $("thermal").style.color="var(--muted)"; }
  if (!fresh("fall") || (!connected && !demoMode)) { setText("fall-label","수신 대기"); setText("fall-caption","로봇의 전도 상태를 확인합니다"); $("fall-label").style.color="var(--text)"; }
  const notice = $("connection-notice"); notice.hidden = connected && current && !demoMode;
  notice.classList.toggle("demo-notice",demoMode);
  notice.textContent = demoMode ? "데모 미리보기 · 로봇에서 수신한 데이터가 아닙니다. 연결 설정에서 실제 연결로 전환할 수 있습니다." : connected ? "서버에 연결되었습니다. 로봇 주행 데이터 수신을 기다리고 있습니다." : "로봇 연결을 기다리고 있습니다. 수신 전 데이터는 표시하지 않습니다.";
}
function subscribe(name,messageType,cb,throttle_rate=0) {
  const topic = new ROSLIB.Topic({ ros,name,messageType,throttle_rate,queue_length:1 }); topic.subscribe(cb); topics.push(topic);
}
function disconnect() {
  connectionGeneration++; clearTimeout(retryTimer); retryTimer=null;
  topics.forEach((topic) => topic.unsubscribe()); topics=[];
  if (ros) { ros.removeAllListeners?.(); ros.close(); ros=null; }
  connected=false;
}
function connect(url) {
  disconnect(); const generation=connectionGeneration;
  Object.keys(stamps).forEach((key) => delete stamps[key]);
  data.temperature=null; data.gasAlarm=false;
  if (typeof ROSLIB === "undefined") { setConnection("연결 모듈 확인 필요","off"); addEvent("상태 수신 모듈을 불러오지 못했습니다. 네트워크를 확인하세요.","warn"); return; }
  setConnection("연결 확인 중","off");
  try { ros=new ROSLIB.Ros({url}); } catch { setConnection("연결 주소 확인 필요","off"); return; }
  ros.on("connection", () => {
    if (generation !== connectionGeneration) return;
    connected=true; demo.stop(); twin.clearTrail(); setConnection("상태 서버 연결됨","on"); addEvent("로봇 상태 서버에 연결되었습니다");
    subscribe("/odom","nav_msgs/msg/Odometry",(m) => onOdom(m.pose.pose.position,m.pose.pose.orientation,m.twist.twist.linear.x),100);
    subscribe("/mission/status","std_msgs/msg/String",(m) => onMission(m.data));
    for (const [topic,kind] of [["/patrol/goal","patrol"],["/return_to_home/goal","rth"],["/source_seeking/goal","seek"]]) subscribe(topic,"geometry_msgs/msg/PoseStamped",(m) => { if (m.header.frame_id) onGoal(kind,m.pose.position); });
    subscribe("/inspection/gauge","std_msgs/msg/Float32",(m) => { if (Number.isFinite(m.data)) { mark("gauge"); data.gauge=m.data; setText("gauge",m.data.toFixed(1)); } });
    subscribe("/inspection/thermal_alert","std_msgs/msg/Bool",(m) => onThermal(m.data));
    subscribe("/inspection/status","std_msgs/msg/String",(m) => onInspection(m.data),500);
    subscribe("/gas/concentration","std_msgs/msg/Float32",(m) => setGas(m.data),250);
    subscribe("/fall_recovery/status","std_msgs/msg/String",(m) => onFall(m.data));
  });
  ros.on("close", () => {
    if (generation !== connectionGeneration) return;
    connected=false; topics.forEach((topic) => topic.unsubscribe()); topics=[]; setConnection("연결 끊김","off"); addEvent("상태 서버 연결이 끊어졌습니다. 재연결을 시도합니다.","warn"); refreshFreshness();
    clearTimeout(retryTimer); retryTimer=setTimeout(() => connect($("ws-url").value.trim()),3000);
  });
  ros.on("error", () => {});
}
const host = location.hostname || "localhost";
$("ws-url").value=params.get("ws") || `ws://${host}:9090`;
$("video-url").value=params.get("video") || `http://${host}:8090`;
const cams=[...document.querySelectorAll(".cam")].map((fig) => ({fig,img:fig.querySelector("img"),state:fig.querySelector(".cam-state"),topic:fig.dataset.topic,retry:null,loaded:false}));
function cameraLive(cam) { clearTimeout(cam.retry); cam.loaded=true; cam.fig.classList.add("live"); cam.fig.classList.remove("off"); cam.state.textContent="LIVE"; }
function startCam(cam) {
  clearTimeout(cam.retry); cam.loaded=false;
  if (demoMode) { cam.img.removeAttribute("src"); cam.fig.classList.add("off"); cam.fig.classList.remove("live"); cam.state.textContent="데모: 영상 없음"; return; }
  const base=$("video-url").value.trim().replace(/\/$/,"");
  cam.fig.classList.remove("live"); cam.fig.classList.add("off"); cam.state.textContent="연결 중";
  const fail=() => { clearTimeout(cam.retry); cam.loaded=false; cam.fig.classList.remove("live"); cam.fig.classList.add("off"); cam.state.textContent="신호 없음"; cam.img.onload=cam.img.onerror=null; cam.img.removeAttribute("src"); cam.retry=setTimeout(() => startCam(cam),3000); };
  cam.img.onload=() => cameraLive(cam); cam.img.onerror=fail;
  cam.retry=setTimeout(() => cam.img.naturalWidth ? cameraLive(cam) : fail(),8000);
  cam.img.src=`${base}/stream?topic=${cam.topic}&type=mjpeg&quality=65&t=${Date.now()}`;
}
function syncThermalTopic() { const cam=cams[1]; const topic=world === "unity" ? cam.fig.dataset.unityTopic : cam.fig.dataset.topic; if(cam.topic !== topic) {cam.topic=topic;startCam(cam);} }
if (world === "unity") cams[1].topic=cams[1].fig.dataset.unityTopic;
$("btn-cam-overlay").addEventListener("click", () => {
  const button=$("btn-cam-overlay"), active=!button.classList.contains("active"); button.classList.toggle("active",active); button.setAttribute("aria-pressed",String(active)); button.textContent=active ? "전방 영상 보기" : "게이지 판독 보기";
  cams[0].topic=active ? cams[0].fig.dataset.altTopic : cams[0].fig.dataset.topic; startCam(cams[0]);
});
const dialog=$("connection-dialog");
$("btn-settings").addEventListener("click", () => { setText("connection-error",""); dialog.showModal(); });
$("btn-close-settings").addEventListener("click", () => dialog.close());
function validEndpoint(value,protocols) { try {return protocols.includes(new URL(value).protocol);} catch {return false;} }
$("connection-form").addEventListener("submit",(event) => {
  event.preventDefault(); const ws=$("ws-url").value.trim(),video=$("video-url").value.trim();
  if (!validEndpoint(ws,["ws:","wss:"]) || !validEndpoint(video,["http:","https:"])) { setText("connection-error","상태 서버는 ws:// 또는 wss://, 영상 서버는 http:// 또는 https:// 주소를 입력하세요."); return; }
  demoMode=false; demo.stop(); $("btn-demo").textContent="데모 미리보기"; Object.keys(stamps).forEach((key) => delete stamps[key]);
  data.gasAlarm=false; data.temperature=null; const url=new URL(location.href); url.searchParams.delete("demo"); history.replaceState(null,"",url);
  connect(ws); cams.forEach(startCam); dialog.close(); refreshFreshness();
});
$("btn-demo").addEventListener("click", () => { disconnect(); demoMode=true; data.gasAlarm=false; data.temperature=null; setConnection("데모 데이터","demo"); demo.start(); cams.forEach(startCam); dialog.close(); addEvent("데모 미리보기를 시작했습니다","warn"); refreshFreshness(); });
const demo={ timer:null, reset() { const wps=WORLDS[world].waypoints; this.wps=[...wps,wps[0]];this.i=1;this.x=wps[0].x;this.y=wps[0].y;this.yaw=0;this.dwell=0;twin.clearTrail(); }, start() { if(this.timer)return; this.reset();let last=performance.now();this.timer=setInterval(() => { const now=performance.now();this.step(Math.min(.2,(now-last)/1000));last=now; },100); }, stop() { clearInterval(this.timer);this.timer=null; }, step(dt) {
  const target=this.wps[this.i]; let v=0;
  if(this.dwell>0) {this.dwell-=dt;onMission(`inspect:${target.name}`);if(this.dwell<=0)this.i=(this.i+1)%this.wps.length || 1;}
  else { const dx=target.x-this.x,dy=target.y-this.y,d=Math.hypot(dx,dy),error=Math.atan2(Math.sin(Math.atan2(dy,dx)-this.yaw),Math.cos(Math.atan2(dy,dx)-this.yaw));this.yaw+=Math.max(-dt,Math.min(dt,error));v=Math.abs(error)<.4?Math.min(.8,d):.05;this.x+=v*dt*Math.cos(this.yaw);this.y+=v*dt*Math.sin(this.yaw);onMission(`goto:${target.name}`);onGoal("patrol",target);if(d<.15)this.dwell=2; }
  onOdom({x:this.x,y:this.y,z:.4},{x:0,y:0,z:Math.sin(this.yaw/2),w:Math.cos(this.yaw/2)},v);setGas(0);onFall("idle");onThermal(false);mark("gauge");setText("gauge",this.dwell>0?"42.0":"—");
}};
function tickUI() {
  const date=new Date(); $("system-clock").dateTime=date.toISOString(); setText("system-clock",new Intl.DateTimeFormat("ko-KR",{timeZone:"Asia/Seoul",month:"2-digit",day:"2-digit",hour:"2-digit",minute:"2-digit",second:"2-digit",hour12:false}).format(date)+" KST");
  for(const cam of cams) if(!demoMode && !cam.loaded && cam.img.naturalWidth) cameraLive(cam);
  setText("camera-summary",`${cams.filter((cam) => cam.loaded).length} / 2 채널 연결`);refreshFreshness();
}
cams.forEach(startCam);
if(demoMode){setConnection("데모 데이터","demo");demo.start();}else connect($("ws-url").value);
tickUI();setInterval(tickUI,1000);
