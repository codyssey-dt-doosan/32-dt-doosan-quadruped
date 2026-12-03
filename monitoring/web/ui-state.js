// Display states are derived only from received data, never from the socket alone.
export function missionState(status = "") {
  const [phase, ...rest] = status.split(":");
  const waypoint = rest.join(":").trim();
  const names = { "01_Ramp_Approach":"경사로 진입", "02_Ramp_Top":"경사로 상단", "03_Corridor_Clear":"복도 통과", "04_Factory_Entry":"공장 진입", Transit_0_0:"공장 연결 통로", North_Aisle:"북측 통로", Inspect_Gauges:"게이지 점검 지점", Machine_East:"동측 설비", Gas_Leak_Approach:"가스 점검 지점", East_Aisle:"동측 통로", South_Aisle:"남측 통로", Return_Aisle:"복귀 통로", Transit_6_0:"복귀 연결 통로", Factory_Exit:"공장 출구", Corridor_Clear_Return:"복도 재합류", Corridor_Return:"복귀 복도", Home:"출발 지점" };
  const location = names[waypoint] || waypoint.replaceAll("_", " ");
  if (phase === "complete" || phase === "home_safe" || status === "return_to_home: HOME") return { title:"복귀 완료", detail:location || "출발 지점 도착", returning:true, complete:true };
  if (["return", "return_to_home"].includes(phase)) return { title:"복귀 중", detail:location || "출발 지점으로 이동", returning:true, complete:false };
  if (["inspect", "dwell", "read"].includes(phase)) return { title:"점검 중", detail:location || "설비 데이터 확인", returning:false, complete:false };
  if (phase === "waiting") return { title:"수신 대기", detail:"로봇 위치를 확인하고 있습니다", returning:false, complete:false };
  if (phase === "settling") return { title:"정지 확인 중", detail:location || "도착 지점에서 정지 확인", returning:true, complete:false };
  if (phase === "goto") return { title:"순찰 중", detail:location, returning:/^(Return_Aisle|Transit_6_0|Factory_Exit|Corridor_Clear_Return|Corridor_Return|Home)$/.test(waypoint), complete:false };
  return { title:status ? "미션 진행 중" : "수신 대기", detail:location || status || "경유점 정보를 기다리고 있습니다", returning:false, complete:false };
}
export function gasState(value, alarm = false) {
  if (!Number.isFinite(value)) return { label:"수신 대기", tone:"neutral" };
  if (alarm) return { label:"노출 경보", tone:"danger" };
  if (value >= 50) return { label:"경보", tone:"danger" };
  if (value >= 20) return { label:"주의", tone:"warn" };
  return { label:"정상", tone:"ok" };
}
export function fallState(status) {
  const states = { idle:["전도 없음","전도 감시 데이터 수신 중","ok"], fallen:["전도 감지","로봇 상태 확인이 필요합니다","danger"], failed:["주행 중지","전도 복구 중지 상태입니다","danger"], recovering:["복구 중","로봇 자세 회복을 확인하고 있습니다","warn"], recovered:["자세 회복","회복 상태가 수신되었습니다","ok"] };
  const [title,detail,tone] = states[status] || ["수신 대기","로봇의 전도 상태를 확인합니다","neutral"];
  return { title,detail,tone };
}
export const isFresh = (stamp, now, maxAge = 5000) => Number.isFinite(stamp) && now >= stamp && now - stamp <= maxAge;
