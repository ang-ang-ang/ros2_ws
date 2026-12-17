"use strict";
const $ = id => document.getElementById(id);
const partLabels = {l:"左臂",r:"右臂",b:"腰部 / 躯干",h:"头部"};
let config=null, state=null, socket=null, lease=null, connected=false, pending=false, heartbeatPending=false;
let lastFrame=0, events=0, reconnectTimer=null, toastTimer=null, partsSignature="", lastServerError="";
let previewPending=false;

function log(message,error=false){
  if(events===0) $("event-log").replaceChildren();
  const item=document.createElement("li"), time=document.createElement("time"), text=document.createElement("span");
  time.textContent=new Date().toLocaleTimeString("zh-CN",{hour12:false}); text.textContent=message;
  item.append(time,text); if(error)item.classList.add("error");
  $("event-log").prepend(item); while($("event-log").children.length>60)$("event-log").lastChild.remove();
  $("event-count").textContent=`${++events} 条`;
}
function toast(message,error=false){
  $("toast").textContent=message;$("toast").className="show"+(error?" error":"");
  clearTimeout(toastTimer);toastTimer=setTimeout(()=>$("toast").className="",5000);log(message,error);
}
async function api(path,method="GET",body){
  const headers={};if(body!==undefined)headers["Content-Type"]="application/json";
  if(lease)headers["X-Control-Lease"]=lease.id;
  const response=await fetch(path,{method,headers,body:body===undefined?undefined:JSON.stringify(body),signal:AbortSignal.timeout(path==="/api/waist/preview"?120000:10000)});
  let data={};try{data=await response.json();}catch{}
  if(!response.ok){
    let detail=data.detail||`HTTP ${response.status}`;
    if(Array.isArray(detail))detail=detail.map(x=>`${x.loc.join(".")}: ${x.msg}`).join("；");
    throw new Error(typeof detail==="string"?detail:JSON.stringify(detail));
  }
  return data;
}
function currentFresh(){return connected&&state?.ready&&state?.healthy&&(performance.now()-lastFrame<1500);}
function setConnection(value){
  connected=value;
  $("connection").replaceChildren();const dot=document.createElement("i");dot.className="dot"+(value?" online":"");
  $("connection").append(dot,document.createTextNode(value?"实时连接":"连接中断"));
  updateControls();
}
function clearLease(){lease=null;updateControls();}
function updateControls(){
  window.updateSpatialControls?.();
  const fresh=currentFresh(), control=state?.control||{}, locked=pending||control.busy||control.stopping;
  $("stop").disabled=!connected;
  $("acquire").disabled=!fresh||!!lease||control.leased||locked||config?.read_only;
  $("release").disabled=!lease||!connected;
  $("lift-preview").disabled=!fresh||locked||previewPending||!state?.waist?.available;
  $("lift-execute").disabled=!fresh||!lease||locked||previewPending||!state?.waist?.available||!!state?.powered_mask;
  $("lease-state").textContent=control.stopping?"停止清理中":lease?"本页已接管":control.leased?"其他客户端控制中":"观察模式";
  $("lease-owner").textContent=lease?`心跳续约 · 剩余 ${Math.ceil(control.lease_expires_in||0)} s`:control.owner||"连接不会自动上电";
  for(const card of document.querySelectorAll(".part")){
    const key=card.dataset.part, data=state?.parts?.[key], owned=control.owned_part===key;
    const invalid=!!data?.out_of_limits?.length;
    card.classList.toggle("stale",!fresh);
    card.querySelector(".power-on").disabled=!fresh||!lease||locked||!!control.owned_part||invalid;
    card.querySelector(".power-off").disabled=!fresh||!lease||locked||!owned;
    for(const btn of card.querySelectorAll(".joint-buttons button"))btn.disabled=!fresh||!lease||locked||!owned||invalid;
    const badge=card.querySelector(".part-badge");badge.textContent=owned?"已上电":"未接管上电";badge.classList.toggle("on",owned);
  }
  $("control-hint").textContent=!connected?"状态连接中断，控制已禁用":!fresh?"反馈未就绪，等待新鲜状态":config?.read_only?"服务器处于只读模式":locked?"命令执行中，完成后可继续":lease?"给目标分区上电后，点击关节 − / ＋":"接管控制 → 选择分区上电 → 点击关节 − / ＋";
}
function buildParts(parts){
  const signature=Object.entries(parts).map(([k,p])=>`${k}:${p.names.join(",")}`).join("|");
  if(signature===partsSignature)return;partsSignature=signature;$("parts").replaceChildren();
  for(const key of ["l","r","b","h"]){
    const p=parts[key];if(!p)continue;
    const card=document.createElement("article");card.className="part panel";card.dataset.part=key;
    card.innerHTML=`<div class="part-heading"><div><h2></h2><div class="part-subtitle"></div></div><div class="part-actions"><span class="part-badge"></span><button class="power-on">上电</button><button class="power-off">下电</button></div></div><div class="joint-head"><span>关节</span><span>当前角度</span><span>软限位 / 位置</span><span>点动调整</span></div><div class="joint-rows"></div><div class="part-note"></div>`;
    card.querySelector("h2").textContent=partLabels[key];card.querySelector(".part-subtitle").textContent=`${p.dof} AXES / JOINT POSITION`;
    card.querySelector(".power-on").onclick=()=>command("power-on",{part:key},`${partLabels[key]}上电`);
    card.querySelector(".power-off").onclick=()=>command("power-off",undefined,`${partLabels[key]}下电`);
    for(let i=0;i<p.dof;i++){
      const row=document.createElement("div");row.className="joint-row";row.dataset.axis=i+1;
      row.innerHTML=`<div class="joint-name">J${i+1}<small></small></div><div class="joint-angle"><span>—</span><em>°</em></div><div class="joint-limit"><span></span><div class="track"><i></i></div></div><div class="joint-buttons"><button class="minus" type="button">−</button><button class="plus" type="button">＋</button></div>`;
      row.querySelector("small").textContent=p.names[i];
      for(const [cls,sign] of [["minus",-1],["plus",1]]){
        const button=row.querySelector("."+cls);button.setAttribute("aria-label",`${partLabels[key]} J${i+1} ${sign<0?"减少":"增加"}`);
        button.onclick=()=>jog(key,i+1,sign);
      }
      card.querySelector(".joint-rows").append(row);
    }
    $("parts").append(card);
  }
}
function render(next){
  state=next;lastFrame=performance.now();
  if(lease&&!state.control.leased)clearLease();
  buildParts(state.parts||{});
  let axes=0;for(const [key,p] of Object.entries(state.parts||{})){
    axes+=p.dof;const card=document.querySelector(`[data-part="${key}"]`);if(!card)continue;
    p.degrees.forEach((value,i)=>{
      const row=card.querySelector(`[data-axis="${i+1}"]`),lo=p.lower_deg[i],hi=p.upper_deg[i];
      row.querySelector(".joint-angle span").textContent=value.toFixed(3);
      row.querySelector(".joint-limit>span").textContent=`${lo.toFixed(1)} ～ ${hi.toFixed(1)}°`;
      row.querySelector(".track i").style.width=`${Math.max(0,Math.min(100,(value-lo)/(hi-lo)*100))}%`;
      row.classList.toggle("outside",value<lo||value>hi);
    });
    card.querySelector(".part-note").textContent=p.out_of_limits.length?`反馈超限：J${p.out_of_limits.join(" / J")}，该分区禁止上电与点动`:key==="b"?"整体升高请使用上方“腰部整体抬升”面板。":"相对当前反馈移动；每次只改变一个关节目标。";
  }
  $("axis-count").textContent=axes||"—";
  $("robot-state").textContent=!state.ready?"反馈未就绪":!state.healthy?"反馈异常":state.control.busy?"命令执行中":"正常";
  $("diagnostic").textContent=state.error||state.diagnostics||"—";$("diagnostic").title=$("diagnostic").textContent;
  $("freshness").textContent=state.ready?`反馈年龄 ${state.feedback_age_ms??"—"} ms · 页面 ${config.state_hz} Hz`:"等待新鲜反馈";
  $("powered").textContent=Object.entries({l:1,r:2,b:4,h:8}).filter(([,mask])=>(state.powered_mask||0)&mask).map(([key])=>partLabels[key]).join("、")||"全部下电";
  $("mode").textContent=`模式 ${state.robot_mode??"—"} / 掩码 ${state.powered_mask??"—"}`;
  const waist=state.waist;
  $("waist-height").textContent=waist?.available?waist.height_cm.toFixed(1):"—";
  if(waist?.active&&state.control.busy){
    $("lift-status").className="running";
    const phase=waist.segment_phase==="waiting_feedback"?" · 等待实际反馈到位":waist.segment_phase==="settling"?" · 到位稳定性检查":"";
    $("lift-status").textContent=`正在抬升：${(waist.current_lift_cm||0).toFixed(2)} / ${waist.requested_cm} cm · 已完成 ${waist.completed_segments} / ${waist.total_segments} 段${phase}`;
  }
  for(const [key,data] of Object.entries(state.cameras||{})){
    const card=document.querySelector(`[data-camera="${key}"]`);if(!card)continue;
    const status=card.querySelector(".camera-status");status.textContent=data.available?`LIVE · ${data.age_ms} ms`:"无新鲜图像";status.classList.toggle("live",data.available);
    card.querySelector("img").style.opacity=data.available?"1":"0.25";
    if(!data.available){card.querySelector(".camera-placeholder").classList.remove("hidden");card.querySelector(".camera-placeholder").textContent=data.error||"等待相机图像";}
    else if(card.querySelector("img").classList.contains("loaded"))card.querySelector(".camera-placeholder").classList.add("hidden");
  }
  if(state.control.last_error&&state.control.last_error!==lastServerError){lastServerError=state.control.last_error;log(lastServerError);}
  updateControls();
}
function cameras(){
  for(const [key,data] of Object.entries(config.cameras)){
    const card=document.querySelector(`[data-camera="${key}"]`),img=card.querySelector("img");
    const wristPresentation={
      "/camera/d405_260322274065/color/image_raw":{label:"右腕相机（A）· 260322274065",badge:"RIGHT WRIST · A"},
      "/camera/d405_260322276369/color/image_raw":{label:"左腕相机（B）· 260322276369",badge:"LEFT WRIST · B"}
    }[data.topic];
    const cameraLabel=wristPresentation?.label||data.label;
    card.querySelector("strong").textContent=cameraLabel;card.querySelector("img").alt=cameraLabel+" 实时画面";
    if(wristPresentation)card.querySelector(".camera-badge").textContent=wristPresentation.badge;
    card.querySelector(".camera-topic").textContent=data.topic;card.querySelector(".camera-topic").title=data.topic;
    img.onload=()=>{img.classList.add("loaded");};
    img.onerror=()=>{img.classList.remove("loaded");card.querySelector(".camera-placeholder").classList.remove("hidden");};
    img.src=`/api/cameras/${key}/stream.mjpg?connection=${Date.now()}`;
  }
}
function connectSocket(){
  if(socket)socket.close();clearTimeout(reconnectTimer);
  socket=new WebSocket(`${location.protocol==="https:"?"wss:":"ws:"}//${location.host}/ws/state`);
  socket.onopen=()=>{setConnection(true);log("状态实时连接已建立");};
  socket.onmessage=event=>{try{render(JSON.parse(event.data));}catch(error){console.error(error);}};
  socket.onclose=()=>{setConnection(false);clearLease();$("robot-state").textContent="连接中断";$("freshness").textContent="显示已停止更新";reconnectTimer=setTimeout(connectSocket,2000);};
  socket.onerror=()=>socket.close();
}
async function initialize(){
  config=await api("/api/config");$("login-panel").classList.add("hidden");
  $("backend").textContent=config.backend==="mock"?"模拟模式 MOCK":"真机 ROS 2";$("backend").className="tag "+config.backend;
  $("step").max=config.max_step_deg;
  for(const button of document.querySelectorAll("[data-step]"))button.disabled=Number(button.dataset.step)>config.max_step_deg;
  if(Number($("step").value)>config.max_step_deg)$("step").value=config.max_step_deg;
  $("refresh-cameras").disabled=false;cameras();connectSocket();
}
async function command(kind,body,label){
  if(pending||!currentFresh()||!lease)return;
  pending=true;updateControls();
  try{
    let job=await api(`/api/control/${kind}`,"POST",body);log(`${label}：已接收`);
    const deadline=Date.now()+(kind==="lift"?6000000:kind==="jog"?900000:kind==="endpoint"?180000:45000);
    while(job.status==="queued"||job.status==="running"){
      if(Date.now()>deadline)throw new Error("命令等待超时，请使用停止按钮确认状态");
      await new Promise(resolve=>setTimeout(resolve,150));job=await api(`/api/jobs/${job.id}`);
    }
    if(job.status!=="succeeded")throw new Error(job.error||"命令未完成");
    if(kind==="lift"){
      $("lift-status").className="";
      $("lift-status").textContent=`抬升完成：模型反馈升高 ${job.result.measured_lift_cm.toFixed(2)} cm · ${job.result.segment_count} 段 · 躯干已下电`;
    }
    toast(`${label}：完成`);
  }catch(error){if(kind==="lift"){$("lift-status").className="error";$("lift-status").textContent=error.message;}toast(error.message,true);}
  finally{pending=false;updateControls();}
}
function jog(part,axis,sign){
  const step=Number($("step").value),speed=Number($("speed").value);
  if(!Number.isFinite(step)||step<1||step>config.max_step_deg)return toast(`角度步长应为 1～${config.max_step_deg}°`,true);
  if(!Number.isFinite(speed)||speed<0.1||speed>5)return toast("速度比例应为 0.1～5%",true);
  command("jog",{part,axis,delta_deg:step*sign,speed_scale:speed/100},`${partLabels[part]} J${axis} ${sign>0?"+":"−"}${step}°`);
}
$("login-form").onsubmit=async event=>{
  event.preventDefault();$("connect-button").disabled=true;$("login-error").textContent="";
  try{await api("/api/session","POST",{token:$("token").value});$("token").value="";await initialize();}
  catch(error){$("login-error").textContent=error.message;}
  finally{$("connect-button").disabled=false;}
};
$("acquire").onclick=async()=>{try{lease=await api("/api/control/lease","POST",{owner:`网页 ${crypto.randomUUID?crypto.randomUUID().slice(0,6):Date.now().toString(36)}`});toast("控制权已接管，请给所需分区上电");updateControls();}catch(error){toast(error.message,true);}};
$("release").onclick=async()=>{try{await api("/api/control/lease","DELETE");clearLease();toast("已释放控制，正在停止并下电");}catch(error){toast(error.message,true);}};
$("stop").onclick=async()=>{try{await api("/api/control/stop","POST");clearLease();toast("已请求停止并下电，等待状态反馈");}catch(error){toast(`停止请求未确认：${error.message}`,true);}};
$("refresh-cameras").onclick=cameras;
function liftArguments(){
  const height=Number($("lift-cm").value),speed=Number($("lift-speed").value);
  if(!Number.isFinite(height)||height<1||height>30)throw new Error("额外抬升量应为 1～30 cm");
  if(!Number.isFinite(speed)||speed<0.1||speed>2)throw new Error("抬升速度应为 0.1～2%");
  return {height_cm:height,speed_scale:speed/100};
}
$("lift-preview").onclick=async()=>{
  previewPending=true;updateControls();$("lift-status").className="running";$("lift-status").textContent="正在检查完整抬升路径，不产生动作…";
  try{
    const result=await api("/api/waist/preview","POST",liftArguments());
    $("lift-status").className="";$("lift-status").textContent=`路径检查通过：额外 +${result.height_cm} cm · ${result.segment_count} 段，每段最多 ${result.max_segment_cm.toFixed(1)} cm · 执行前会根据实时姿态重新检查`;
    log($("lift-status").textContent);
  }catch(error){$("lift-status").className="error";$("lift-status").textContent=error.message;toast(error.message,true);}
  finally{previewPending=false;updateControls();}
};
$("lift-execute").onclick=()=>{try{command("lift",liftArguments(),`腰部整体抬升 +${$("lift-cm").value} cm`);}catch(error){toast(error.message,true);}};
for(const button of document.querySelectorAll("[data-height]"))button.onclick=()=>{$("lift-cm").value=button.dataset.height;for(const b of document.querySelectorAll("[data-height]"))b.classList.toggle("selected",b===button);};
$("lift-cm").oninput=()=>{for(const b of document.querySelectorAll("[data-height]"))b.classList.toggle("selected",Number(b.dataset.height)===Number($("lift-cm").value));};
for(const button of document.querySelectorAll("[data-step]"))button.onclick=()=>{$("step").value=button.dataset.step;for(const b of document.querySelectorAll("[data-step]"))b.classList.toggle("selected",b===button);};
$("step").oninput=()=>{for(const b of document.querySelectorAll("[data-step]"))b.classList.toggle("selected",Number(b.dataset.step)===Number($("step").value));};
setInterval(async()=>{
  if(!lease||!currentFresh()||document.hidden||heartbeatPending)return;
  heartbeatPending=true;
  try{await api("/api/control/heartbeat","POST");}
  catch(error){clearLease();toast(`控制心跳中断：${error.message}`,true);}
  finally{heartbeatPending=false;}
},1000);
setInterval(()=>{if(connected&&performance.now()-lastFrame>1500){$("robot-state").textContent="状态更新超时";updateControls();}},400);
document.addEventListener("visibilitychange",()=>{
  if(document.hidden&&lease){api("/api/control/lease","DELETE").catch(()=>{});clearLease();log("页面切至后台，已释放控制");}
});
window.addEventListener("pagehide",()=>{
  if(lease)fetch("/api/control/lease",{method:"DELETE",headers:{"X-Control-Lease":lease.id},keepalive:true}).catch(()=>{});
});
initialize().catch(()=>{});
