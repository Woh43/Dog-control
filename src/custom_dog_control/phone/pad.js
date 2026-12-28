"use strict";
const SERVICE="54574300-e653-4988-8b09-2b8024f21416";
const INPUT="54574301-e653-4988-8b09-2b8024f21416";
// Keep the neutral heartbeat and button repetition window independent of
// joystick edits. These are minimum gaps between changed stick commands.
const PERIOD=50, LAN_DRIVE_MS=20, BLE_DRIVE_MS=25, TIMEOUT=180, SETTLE=500;
const $=s=>document.querySelector(s), all=s=>[...document.querySelectorAll(s)];
const actions=all("[data-action]");
const names=["","标定","起身 / 停车","行走使能","趴下 / 复位","软件急停"];
const durations=[0,1000,700,700,1200];
const pads=[$("#move"),$("#turn")];
const touches=new Map(), axes=[0,0,0];
let link=null, armed=false, waiting=null, pending=null, hold=null;

// No credentials or arming state survive a disconnect.
const transports=all("[data-transport]");
let transport=location.protocol==="https:" && /^\d+\.\d+\.\d+\.\d+$/.test(location.hostname)?"lan":"ble";
let toast,stale;
const modes=["PASSIVE","CALIBRATION","STAND_UP","MPC_STANCE","MPC_TROT","FAULT","LIE_DOWN","STAND_RECOVERY"];
const modeNames=["被动","标定","起身","站立","行走","故障","趴下","起身恢复"];
function message(text,warn=false){
  const el=$("#tip");
  el.textContent=text;
  el.classList.toggle("warn",warn);
  el.hidden=false;
  clearTimeout(toast);
  toast=setTimeout(()=>{el.hidden=true},warn?4500:2250);
}
function render(){
  const live=!!link?.live, ready=!!link?.ready;
  $("#state").textContent=ready?(armed?"已启用":"已连接"):live?"正在回中":link?"正在连接":"未连接";
  $("main").classList.toggle("connected",live);
  $("#link").classList.toggle("online",!!link);
  $("#link span").textContent=live?"断开":link?"取消":"连接";
  $("#estop").disabled=!live;
  $("#lock").disabled=!armed && !waiting && pending?.action!==3 && hold?.action!==3;
  $("#lock span").textContent=$("#lock").disabled?"已锁定":"锁定";
  $(".deck").classList.toggle("enabled",armed);
  for(const button of actions) {
    const action=Number(button.dataset.action);
    button.disabled=!ready || !!pending || !!waiting || (!!hold && hold.button!==button) ||
      (action===3 && !!link?.target && !link.canTrot);
    button.setAttribute("aria-label",(link?.target==="sim"?"点按":"长按")+names[action]);
  }
  for(const button of transports){
    button.setAttribute("aria-pressed",String(button.dataset.transport===transport));
    button.disabled=pending?.action===5;
  }
  $("#link").disabled=pending?.action===5;
}
function label(selector,text){
  const el=$(selector);
  if(el.textContent!==text) el.textContent=text;
}
function showBattery(value){
  // Missing or stale robot feedback must never look like an empty battery.
  const valid=Number.isFinite(value) && value>=0 && value<=100;
  $("#battery").hidden=!valid;
  if(valid){
    label("#battery span",Math.round(value)+"%");
    $("#charge").setAttribute("width",String(value*.19));
  }
}
// Stable wire codes from phone_diagnostics.py. Never insert raw controller
// text or the retained SDK "last event" in the browser.
const reasons=[
  "", "电机通信异常", "电机通信超时", "电机未回包", "电机回包不完整",
  "电机回包无效", "电机报错", "串口传输异常", "重试后电机仍未响应",
  "IMU 数据无效或超时", "机身状态估计失效", "NMPC 求解异常", "运动策略过期或无效",
  "WBC 求解失败", "机身倾角超限", "机身水平速度超限", "关节角度超限",
  "关节速度超限", "关节力矩超限", "电机温度过高", "物理急停已触发",
  "软件急停已触发", "起身超时，未能稳定站立", "趴下失败，请检查关节反馈与目标姿态",
  "启动对位已中止，需重启", "力矩指令或预算无效", "姿态保护，正在减速",
  "姿态保护，已请求停车", "高度保护，已请求停车", "站立控制交接异常",
  "关节反馈无效", "控制器故障，详情请查看主控日志"
];
const legs=["右前","左前","右后","左后"], parts=["髋","大腿","小腿"];
const partName=i=>legs[Math.floor(i/3)]+parts[i%3];
const validBits=n=>Number.isInteger(n)&&n>=0&&n<=4095?n:0;
const motorEvent=n=>n>=1&&n<=8;
function jointNames(mask){
  const names=[];
  for(let i=0;i<12;i++) if(mask&(1<<i)) names.push(partName(i));
  return names;
}
function explain(code,mask,error){
  const names=jointNames(mask);
  const target=names.length===12?"全部 12 轴":names.join("、");
  const msg=code===6 && error?"电机报错（码 "+error+"）":reasons[code]||reasons[31];
  if(names.length>1 && motorEvent(code)) return target+"反馈异常，最近事件为"+msg;
  return target+msg;
}
let redMask=0,liveMask=0,latchedMask=0,pinned=null;
function highlight(){
  const historical=!liveMask && !$("#logPanel").hidden && !!latchedMask;
  const mask=historical?latchedMask:liveMask;
  const names=jointNames(mask);
  const target=names.length===1?names[0]:names.length+" 轴";
  if(mask) label("#jointAlert",historical?"故障时 · "+target:target+"通信异常");
  $("#jointAlert").hidden=!mask;
  if(mask===redMask) return;
  redMask=mask;
  const layer=$("#highlight");
  layer.replaceChildren();
  for(let i=0;i<12;i++){
    if(!(mask&(1<<i))) continue;
    const tile=document.createElementNS("http://www.w3.org/2000/svg","use");
    tile.setAttribute("href","#redParts");
    tile.setAttribute("x",String(-570*(i%4)));
    tile.setAttribute("y",String(-390*Math.floor(i/4)));
    layer.append(tile);
  }
}
function logEntry(type,text,error=false){
  const item=document.createElement("li"), tag=document.createElement("b"), time=document.createElement("time");
  time.textContent=new Date().toTimeString().slice(0,8);
  tag.textContent=type;
  item.classList.toggle("error",error);
  item.append(time,tag,document.createTextNode(text));
  const list=$("#logList");
  if(pinned && !error) pinned.after(item);
  else list.prepend(item);
  if(list.children.length>12) list.lastElementChild.remove();
  $("#logEmpty").hidden=true;
  if($("#logPanel").hidden) $("#notice").hidden=false;
  return item;
}
let lastFault="",lastWarning="",recentWarning="",hadDiag=false;
function diagnostics(data,mode){
  const d=data.diag;
  const fault=d?.fault||0, warning=d?.warning||0;
  // If the short outage ended between polls, Logs can still locate the
  // original fault. Never present that historical location as a live loss.
  const mask=motorEvent(warning)?validBits(d.motor_mask):0;
  const fmask=validBits(d?.fault_mask);
  liveMask=mask;
  latchedMask=motorEvent(fault)?fmask:0;
  highlight();
  const faultKey=fault?[fault,fmask,d.fault_error].join("/"):"";
  const warningKey=warning?[warning,mask,d.motor_error].join("/"):"";
  const recentKey=d?.recent_warning?[d.recent_warning,validBits(d.recent_mask)].join("/"):"";
  if(!d){
    if(hadDiag && link?.live) logEntry("警告","控制诊断更新中断");
    hadDiag=false;
    // Silence and link loss are not evidence that a fault has cleared.
    if(!link){
      lastFault=lastWarning=recentWarning="";
      pinned=null;
    }
  }else{
    hadDiag=true;
    if(faultKey!==lastFault) pinned=null;
    if(warningKey && warningKey!==lastWarning && warningKey!==faultKey){
      logEntry("警告",explain(warning,mask,d.motor_error));
    }else if(!warningKey && lastWarning && motorEvent(Number(lastWarning.split("/")[0]))){
      logEntry("恢复",fault?"电机通信恢复，故障仍锁存":"电机通信恢复");
    }else if(recentKey && recentKey!==recentWarning && !lastWarning &&
             !faultKey.startsWith(recentKey+"/")){
      logEntry("短时警告",explain(d.recent_warning,validBits(d.recent_mask),0));
    }
    if(faultKey && faultKey!==lastFault) pinned=logEntry("故障",explain(fault,fmask,d.fault_error),true);
    if(!fault && lastFault) logEntry("恢复","控制器已退出故障状态");
    lastFault=faultKey;
    lastWarning=warningKey;
    recentWarning=recentKey;
  }
  $("#logs").classList.toggle("alert",!!(fault||warning||mode==="FAULT"));
  label("#logStatus",!d?(mode==="FAULT"?"未收到故障详情":link?.live?"暂无诊断":"未连接"):
        fault?"故障锁存":warning?"有警告":"无当前告警");
  label("#logEmpty",!d?"等待控制器诊断":"暂无故障或警告");
}
function toggleLogs(open){
  $("#logPanel").hidden=!open;
  $("#logs").setAttribute("aria-expanded",String(open));
  highlight();
  if(open){
    showTiming(link);
    $("#notice").hidden=true;
    $("#logList").scrollTop=0;
  }
}
$("#logs").onclick=()=>{
  if(!$("#logPanel").hidden){toggleLogs(false);return}
  if(hold || pending || touches.size){message("请先松开摇杆和按钮。");return}
  if(armed || waiting) lock();
  toggleLogs(true);
};
$("#logClose").onclick=()=>toggleLogs(false);
document.addEventListener("pointerdown",e=>{
  if(!$("#logPanel").hidden && !e.target.closest("#logPanel,#logs")) toggleLogs(false);
},true);
document.addEventListener("keydown",e=>{if(e.key==="Escape") toggleLogs(false)});
function feedback(data={}){
  clearTimeout(stale);
  for(const key of ["vx","vy","wz"]){
    const n=data[key];
    label("#"+key,Number.isFinite(n)?(Math.abs(n)<.005?0:n).toFixed(2):"—");
  }
  const mode=modes.includes(data.mode)?data.mode:null;
  const target=data.diag?.target;
  const s=link;
  if(s && (target==="real" || target==="sim")){
    if(s.target && s.target!==target){closeLink("控制对象已改变，请重新连接。");return}
    s.target=target;
  }
  if(s?.target){
    if(target!==s.target && pending?.action!==5){
      closeLink("无法确认控制对象，已断开，请重新连接。");
      return;
    }
    const confirmed=target===s.target && !data.diag?.fault && ["MPC_STANCE","MPC_TROT"].includes(mode);
    s.canTrot=confirmed;
    if(pending?.action!==5){
      if((armed || waiting || pending?.action===3 || hold?.action===3) &&
         (!confirmed || (armed && !data.diag?.trot_enabled))){
        lock();
        message("行走反馈不可用或已撤销使能，摇杆已锁。",true);
      }else if(waiting && confirmed && data.diag.trot_enabled===true){
        clearTimeout(waiting);waiting=null;armed=true;
        message("控制器已确认行走使能，松手回中。");
      }
    }
    render();
  }
  label("#target",target==="sim"?"仿真 · 点按":target==="real"?"真机 · 长按":"");
  label("#mode",mode ? modeNames[modes.indexOf(mode)] : (link?.live?"暂无遥测":""));
  if($("#mode").dataset.mode!==(mode||"")) $("#mode").dataset.mode=mode || "";
  $("#mode").classList.toggle("live",!!mode);
  $("#mode").classList.toggle("fault",mode==="FAULT");
  for(const a of actions){
    const expected=[null,"CALIBRATION","MPC_STANCE","MPC_TROT","PASSIVE"][Number(a.dataset.action)];
    a.classList.toggle("current",mode===expected);
  }
  showBattery(data.battery_pct);
  diagnostics(data,mode);
  if(arguments.length) stale=setTimeout(()=>feedback(),650);
}
function decodeBLE(buf){
  if(buf.byteLength!==20 || ![0xb1,0xb2,0xb3,0xb4].includes(buf.getUint8(0))) throw Error("Invalid feedback");
  const speed=i=>buf.getInt16(i,true)===-32768?null:buf.getInt16(i,true)/1000;
  // Legacy 0xB1 carried joint angles. Only 0xB2 defines a battery field.
  const version=buf.getUint8(0);
  const flags=buf.getUint16(18,true);
  const diag=version>=0xb3?{
    fault:buf.getUint8(9),fault_mask:buf.getUint16(10,true),fault_error:buf.getUint8(12),
    warning:buf.getUint8(13),motor_mask:buf.getUint16(14,true),motor_error:buf.getUint8(16),
    recent_warning:buf.getUint8(17),recent_mask:flags&0xfff,
    target:version===0xb4?[null,"sim","real"][(flags>>12)&3]:null,
    trot_enabled:version===0xb4 && !!(flags&0x4000)
  }:null;
  return {mode:modes[buf.getUint8(1)],vx:speed(2),vy:speed(4),wz:speed(6),diag,
          battery_pct:version===0xb1?null:buf.getUint8(8)};
}
function center(pad){
  pad.querySelector(".knob").style.transform="";
  if(pad===pads[0]) axes[0]=axes[1]=0;
  else axes[2]=0;
}
function cancelHold(){
  if(!hold) return;
  clearTimeout(hold.timer);
  hold.button.classList.remove("holding");
  hold=null;
}
function reset(){
  cancelHold();
  pending=null;
  clearTimeout(waiting);waiting=null;
  armed=false;
  for(const pad of pads) center(pad);
  // A finger already touching a stick must lift before it can control it again.
  for(const touch of touches.values()) touch.allowed=false;
}
function closeLink(reason,warn=true){
  const old=link;
  if(old?.live && warn) logEntry("遥控链路",reason);
  link=null;
  showTiming(null);
  reset();
  touches.clear();
  if(old){
    clearInterval(old.delayTimer);
    for(const badge of all(".latency")){badge.textContent="—";delete badge.dataset.quality}
    clearTimeout(old.timer);
    clearTimeout(old.watchdog);
    clearTimeout(old.setupTimeout);
    old.inflight?.reject();
    old.socket?.close();
    old.device?.removeEventListener("gattserverdisconnected",old.lost);
    try{old.device?.gatt?.disconnect()}catch{}
  }
  dismiss();
  feedback();
  render();
  message(reason,warn);
}
function watch(s){
  clearTimeout(s.watchdog);
  s.watchdog=setTimeout(()=>{if(link===s) closeLink("通信超时，摇杆已锁。请重新连接。")},TIMEOUT);
}
function unsafeGap(s){
  return s.live && (performance.now()-s.sentAt>=TIMEOUT || Date.now()-s.wallAt>=TIMEOUT);
}
function expired(s){
  if(link!==s) return true;
  if(!unsafeGap(s)) return false;
  closeLink("通信超时，摇杆已锁。请重新连接。");
  return true;
}
function showTiming(s){
  const values=s?.rtts;
  $("#logTiming").hidden=!values?.length;
  if(!values?.length) return;
  // Time from browser send to ACK, not the robot's mechanical response.
  const sorted=values.slice().sort((a,b)=>a-b);
  label("#logTiming b",sorted[Math.ceil(sorted.length*.95)-1].toFixed(1)+" ms");
  s.timingDue=performance.now()+500;
}
// Use the existing acknowledgements only. A pending write also counts.
function refreshDelay(s){
  if(link!==s) return;
  const now=performance.now();
  s.samples=s.samples.filter(([at])=>now-at<=250);
  const ms=Math.ceil(Math.max(s.writing?now-s.sentAt:0,...s.samples.map(x=>x[1])));
  const node=$(s.socket?"#lanDelay":"#bleDelay");
  node.textContent=ms?ms+" ms":"—";
  if(ms) node.dataset.quality=ms>=100?"slow":"ok";
  else delete node.dataset.quality;
}
function schedule(s){
  if(link!==s || s.busy) return;
  const now=performance.now();
  let due=s.sentAt+PERIOD;
  if(s.urgent) due=now;
  else if(s.changed && armed && !pending) due=Math.min(due,s.nextMotion);
  if(due<=now){send(s);return}
  // Keep an existing earlier timer. Touch events only replace the axes,
  // never enqueue old samples or push a pending transmission further out.
  if(s.timer && s.due<=due) return;
  clearTimeout(s.timer);
  s.due=due;
  s.timer=setTimeout(()=>send(s),Math.ceil(due-now));
}
// The first neutral write may trigger an OS pairing prompt. Only its completion
// starts the watchdog and the half-second neutral-only interval.
async function send(s){
  if(expired(s)) return;
  if(s.busy){s.urgent=true;return}
  clearTimeout(s.timer);
  s.timer=null;
  s.busy=true;
  s.sentAt=performance.now();
  s.wallAt=Date.now();
  // Stop locally even if a write promise never settles.
  if(s.live) watch(s);
  const centerFirst=pending?.centerFirst?pending:null;
  const op=centerFirst?null:pending;
  // DRIVE with zero axes keeps the bridge armed while the controller confirms.
  const action=op?.action ?? (armed || waiting?6:0);
  if(action!==6) s.nextMotion=s.sentAt+PERIOD;
  else if(s.changed || s.urgent) s.nextMotion=s.sentAt+(s.socket?LAN_DRIVE_MS:BLE_DRIVE_MS);
  s.urgent=s.changed=false;
  const packet=new Uint8Array([0xa1,s.seq,action,0,0,0,0]);
  if(action===6 && armed) packet.set(axes,3);
  s.writing=true;
  s.seq=(s.seq+1)&255;
  try{
    if(s.socket){
      await new Promise((resolve,reject)=>{
        s.inflight={seq:packet[1],resolve,reject};
        s.socket.send(packet);
      });
    }else if(typeof s.input.writeValueWithResponse==="function") await s.input.writeValueWithResponse(packet);
    else await s.input.writeValue(packet);
  }catch{
    if(link===s) closeLink("指令未应答，请检查连接和控制权。");
    return;
  }
  if(expired(s)) return;
  s.writing=false;
  if(centerFirst && centerFirst===pending){centerFirst.centerFirst=false;s.urgent=true}
  const writeMs=performance.now()-s.sentAt;
  if(s.live){
    s.samples.push([performance.now(),writeMs]);
    s.rtts[s.rttIndex++%40]=writeMs;
    if(!$("#logPanel").hidden && performance.now()>=s.timingDue) showTiming(s);
  }
  if(!s.live){
    clearTimeout(s.setupTimeout);
    s.live=true;
    s.delayTimer=setInterval(()=>refreshDelay(s),50);
    s.neutralAt=s.sentAt=performance.now();
    s.wallAt=Date.now();
    watch(s);
    message("正在发送中位，请松开摇杆。");
    render();
  }else if(!s.ready && performance.now()-s.neutralAt>=SETTLE){
    s.ready=true;
    message("已连接，请确认机器人当前状态。");
    render();
  }
  if(op && pending===op && ++op.count >= (action===3?2:3)){
    pending=null;
    armed=action===3 && !s.target;
    if(action===3 && s.target){
      waiting=setTimeout(()=>{
        if(link!==s || !waiting) return;
        lock();message("未收到行走使能确认，摇杆已锁。",true);
      },1200);
      s.nextRead=0;
      message("等待控制器确认行走使能。");
    }else message(armed?"摇杆已启用，松手回中。":names[action]+"指令已发送，请目视确认。",action===5);
    render();
  }
  // GATT cannot cancel a read. Only start it with estimated spare time;
  // prefer the latest drive command whenever the radio is falling behind.
  // Holding a fixed deflection still gives us a heartbeat-sized slot, even
  // if the finger never lifts. Don't starve telemetry on a steady command.
  const readBudget=armed && (s.changed || performance.now()<s.nextMotion)?BLE_DRIVE_MS:PERIOD;
  if(s.input?.readValue && !s.noRead && !pending && !s.urgent &&
     performance.now()>=s.nextRead && writeMs<35 &&
     (!armed || (writeMs+s.readMs<readBudget && (!s.changed ||
                  performance.now()+s.readMs<s.nextMotion)))){
    const before=performance.now();
    try{
      const data=decodeBLE(await s.input.readValue());
      if(expired(s)) return;
      s.readMs=performance.now()-before;
      if(s.readMs>65) s.noRead=true;
      feedback(data);
    }catch{ s.noRead=true; }
    s.nextRead=performance.now()+200;
    if(expired(s)) return;
  }
  s.busy=false;
  schedule(s);
}
function urge(){if(link?.live) send(link)}

function dismiss(){
  $("#token").value="";
  $("#sheet").hidden=true;
  if(hold){cancelHold();render()}
}
function showPairing(){
  if(pending || hold || touches.size) return;
  $("#sheet").hidden=false;
  $("#token").focus();
}
function begin(){
  reset();
  link={live:false,ready:false,busy:false,seq:0,nextRead:performance.now()+800,
        readMs:PERIOD,nextMotion:0,samples:[],rtts:[],rttIndex:0,timingDue:0};
  render();
  return link;
}
$("#pair").addEventListener("submit",e=>{
  e.preventDefault();
  if(link || transport!=="lan" || document.hidden) return;
  let token=$("#token").value.trim();
  dismiss();
  const s=begin();
  const fail=()=>{if(link===s) closeLink("局域网断开，请检查密钥、证书和控制权。")};
  try{
    const ws=s.socket=new WebSocket("wss://"+location.host+"/pad");
    s.setupTimeout=setTimeout(fail,7000);
    ws.onclose=ws.onerror=fail;
    ws.onopen=()=>{
      if(link!==s) return;
      ws.send(JSON.stringify({token}));
      token="";
    };
    ws.onmessage=e=>{
      if(link!==s) return;
      try{
        const msg=JSON.parse(e.data);
        if(!s.authenticated){
          if(msg.ready!==true || document.hidden) return fail();
          s.authenticated=true;
          send(s);
        }else if(msg.state && typeof msg.state==="object"){
          feedback(msg.state);
        }else if(s.inflight && msg.ack===s.inflight.seq){
          s.inflight.resolve();
          s.inflight=null;
        }else fail();
      }catch{fail()}
    };
  }catch{fail()}
});
for(const button of transports) button.addEventListener("click",()=>{
  if(button.dataset.transport===transport || pending?.action===5) return;
  if(link) closeLink("原链路已断开，切换后需重新连接和使能。",false);
  transport=button.dataset.transport;
  render();
});
$("#dismiss").onclick=dismiss;
$("#sheet").onclick=e=>{if(e.target===$("#sheet")) dismiss()};
document.addEventListener("keydown",e=>{if(e.key==="Escape") dismiss()});
async function connect(){
  if(link){closeLink("已断开，重新连接后需再次使能。",false);return}
  if(transport==="lan"){
    if(location.protocol!=="https:") message("请从机器人 HTTPS 地址打开遥控器。",true);
    else showPairing();
    return;
  }
  if(!window.isSecureContext || !navigator.bluetooth?.requestDevice){
    message("蓝牙需要支持 Web Bluetooth 的浏览器，iPhone 可用 Bluefy。",true);
    return;
  }
  const s=begin();
  message("请选择机器人，并按系统提示完成蓝牙配对。");
  try{
    const device=await navigator.bluetooth.requestDevice({filters:[{services:[SERVICE]}]});
    if(link!==s) return;
    s.device=device;
    s.lost=()=>{if(link===s) closeLink("蓝牙已断开，摇杆已锁。请重新连接。")};
    device.addEventListener("gattserverdisconnected",s.lost);
    s.setupTimeout=setTimeout(()=>{if(link===s) closeLink("配对超时，请重新连接。")},60000);
    const gatt=await device.gatt.connect();
    if(link!==s){if(link?.device!==device) gatt.disconnect();return}
    const service=await gatt.getPrimaryService(SERVICE);
    if(link!==s) return;
    s.input=await service.getCharacteristic(INPUT);
    if(link!==s) return;
    if(document.hidden){closeLink("页面已离开，请重新连接。");return}
    await send(s);
  }catch{
    if(link===s) closeLink("未连接，请检查蓝牙、配对权限后重新连接。");
  }
}
function lock(){
  if(pending?.action===5) return;
  reset();
  render();
  message("摇杆已锁，已请求回中。请确认停稳。");
  urge();
}
function estop(){
  if(!link?.live || pending?.action===5) return;
  dismiss();
  reset();
  pending={action:5,count:0};
  render();
  message("正在发送软件急停。请确认实机状态。",true);
  urge();
}
function startHold(button,id){
  if(!link?.ready || pending || waiting || hold || button.disabled) return;
  const action=Number(button.dataset.action);
  if(touches.size || axes.some(x=>x!==0)){message("请先松开两个摇杆。",true);return}
  const s=link;
  reset();
  if(s.target==="sim"){
    // A centered packet separates mode requests even on consecutive taps.
    pending={action,count:0,centerFirst:true};
    render();urge();return;
  }
  const h={button,id,action};
  hold=h;
  button.style.setProperty("--hold",durations[action]+"ms");
  button.classList.add("holding");
  render();
  message("按住确认"+names[action]+"，提前松开取消。");
  urge();
  h.timer=setTimeout(()=>{
    if(hold!==h || expired(s)) return;
    cancelHold();
    if(touches.size || !s.ready || document.hidden){render();return}
    pending={action,count:0};
    render();
    message("正在发送"+names[action]+"指令。");
    urge();
  },durations[action]);
}
function moveStick(e){
  const touch=touches.get(e.pointerId);
  if(!touch?.allowed || !armed || !link?.ready) return;
  const pad=touch.pad, box=touch.box || (touch.box=pad.getBoundingClientRect()), radius=box.width*.34;
  if(!(radius>0)) return;
  let x=(e.clientX-box.left-box.width/2)/radius;
  let y=pad===pads[0]?(e.clientY-box.top-box.height/2)/radius:0;
  if(!Number.isFinite(x) || !Number.isFinite(y)){center(pad);urge();return}
  const r=Math.max(1,Math.hypot(x,y));
  x/=r;y/=r;
  // Encode normalized travel directly as signed percentages for both links.
  const vx=axes[0],vy=axes[1],wz=axes[2];
  if(pad===pads[0]){
    axes[0]=Math.round(-y*100);
    axes[1]=Math.round(-x*100);
  }else axes[2]=Math.round(-x*100);
  if(axes[0]!==vx || axes[1]!==vy || axes[2]!==wz){
    link.changed=true;
    schedule(link);
  }
  if(touch.allowed) touch.knob.style.transform="translate("+x*radius+"px,"+y*radius+"px)";
}
function release(e){
  const touch=touches.get(e.pointerId);
  if(touch){
    touches.delete(e.pointerId);
    center(touch.pad);
    if(touch.allowed) urge();
  }
  if(hold?.id===e.pointerId){
    cancelHold();
    render();
    message("已取消，摇杆保持锁定。");
  }
}
for(const pad of pads){
  pad.addEventListener("pointerdown",e=>{
    if(e.button!==0 || [...touches.values()].some(t=>t.pad===pad)) return;
    e.preventDefault();
    pad.setPointerCapture(e.pointerId);
    if(hold){cancelHold();render();message("已取消，请松开摇杆后重试。")}
    touches.set(e.pointerId,{pad,knob:pad.querySelector(".knob"),allowed:armed && !!link?.ready});
    moveStick(e);
  });
  pad.addEventListener("pointermove",moveStick);
}
for(const button of actions){
  button.addEventListener("pointerdown",e=>{
    if(e.button!==0 || link?.target==="sim") return;
    e.preventDefault();
    button.setPointerCapture(e.pointerId);
    startHold(button,e.pointerId);
  });
  button.addEventListener("click",()=>{
    if(link?.target==="sim" && !document.hidden && !expired(link)) startHold(button,null);
  });
  button.addEventListener("pointermove",e=>{
    if(hold?.id!==e.pointerId) return;
    const r=button.getBoundingClientRect();
    if(e.clientX<r.left || e.clientX>r.right || e.clientY<r.top || e.clientY>r.bottom) release(e);
  });
}
for(const type of ["pointerup","pointercancel","lostpointercapture"]) window.addEventListener(type,release,true);
$("#link").addEventListener("click",connect);
$("#lock").addEventListener("click",lock);
$("#estop").addEventListener("pointerdown",e=>{e.preventDefault();estop()});
$("#estop").addEventListener("click",e=>{if(!e.detail) estop()});
function leave(){
  if(link) closeLink("页面失去焦点，已断开。请重新连接。");
  else {reset();dismiss()}
}
window.addEventListener("pagehide",leave);
// The iOS device picker and initial pairing prompt can take focus while
// the pad is locked. After the first neutral response always fail closed.
window.addEventListener("blur",()=>{if(link?.live) leave()});
document.addEventListener("visibilitychange",()=>{if(document.hidden) leave()});
document.addEventListener("contextmenu",e=>{if(e.target!==$("#token")) e.preventDefault()});
function fit(){
  for(const touch of touches.values()) touch.box=null;
  for(const pad of pads){
    const box=pad.parentElement.getBoundingClientRect();
    pad.style.setProperty("--size",Math.floor(Math.min(box.width,box.height,300))+"px");
  }
}
if(window.ResizeObserver){
  const observer=new ResizeObserver(fit);
  for(const pad of pads) observer.observe(pad.parentElement);
}
window.addEventListener("resize",fit);
window.addEventListener("orientationchange",()=>{if(link?.ready && (armed || waiting || hold || pending?.action===3)) lock()});
fit();
render();
feedback();
