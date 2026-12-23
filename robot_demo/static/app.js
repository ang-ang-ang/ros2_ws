"use strict";
const $=id=>document.getElementById(id),partLabels={l:'左臂',r:'右臂',b:'腰部 / 躯干',h:'头部'};
let config=null,state=null,socket=null,lease=null,connected=false,pending=false,heartbeatPending=false;
let lastFrame=0,reconnectTimer=null,toastTimer=null,partsSignature='',previewPending=false,initializationTask=null;
let controlMode='joint',socketOpened=false;
const cameraStreams=new Map();
function log(message,error=false,component='web',details={}){window.OpsLog?.add(message,error,component,details);}
function toast(message,error=false){$('toast').textContent=message;$('toast').className='show'+(error?' error':'');clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').className='',5000);log(message,error);}
async function api(path,method='GET',body){
 const headers={};if(body!==undefined)headers['Content-Type']='application/json';if(lease)headers['X-Control-Lease']=lease.id;
 const timeout=path.includes('/preview')?120000:path.startsWith('/api/perception/head/frame')?2000:10000;
 const response=await fetch(path,{method,headers,body:body===undefined?undefined:JSON.stringify(body),signal:AbortSignal.timeout(timeout)});
 let data={};try{data=await response.json();}catch{}
 if(!response.ok){
  if(response.status===401){$('login-panel').classList.remove('hidden');if(path!=='/api/session'){$('login-error').textContent='认证失效，请使用当前服务的访问密钥重新连接';clearLease();if(socket)socket.close(1000,'authentication expired');}}
  let detail=data.detail||`HTTP ${response.status}`;if(Array.isArray(detail))detail=detail.map(x=>`${x.loc.join('.')}: ${x.msg}`).join('；');throw Error(typeof detail==='string'?detail:JSON.stringify(detail));
 }return data;
}
function currentFresh(){return connected&&state?.ready&&state?.healthy&&performance.now()-lastFrame<1500;}
function clearLease(){lease=null;updateControls();}
function setConnection(value){connected=value;$('connection').replaceChildren();const dot=document.createElement('i');dot.className='dot'+(value?' online':'');$('connection').append(dot,document.createTextNode(value?'实时连接':'连接中断'));updateControls();}
function setControlMode(mode){controlMode=mode;document.body.dataset.controlMode=mode;for(const b of document.querySelectorAll('[data-control-mode]')){if(b.tagName!=='BUTTON')continue;const selected=b.dataset.controlMode===mode;b.classList.toggle('selected',selected);b.setAttribute('aria-selected',String(selected));}$('endpoint-panel').classList.toggle('hidden',mode!=='endpoint');$('joint-workspace-note').classList.toggle('hidden',mode!=='joint');$('joint-mode-badge').textContent=mode==='joint'?'点动模式':'仅观察 · 末端模式';window.invalidateEndpoint?.('控制模式已切换，请重新规划');updateControls();log(mode==='joint'?'切换至关节控制':'切换至末端控制');}
for(const button of document.querySelectorAll('button[data-control-mode]'))button.onclick=()=>setControlMode(button.dataset.controlMode);
function updateControls(){
 const fresh=currentFresh(),c=state?.control||{},locked=pending||previewPending||c.busy||c.stopping;
 $('stop').disabled=!connected;$('acquire').disabled=lease?!connected||c.stopping:!fresh||c.leased||locked||config?.read_only;
 $('acquire').textContent=lease?'已接管 · 释放控制':'接管控制';
 $('lease-state').textContent=c.stopping?'停止清理中':lease?'本页已接管':c.leased?'其他客户端控制中':'观察模式';
 $('lease-owner').textContent=lease?(c.power_policy==='retain'?'多分区保持上电':'单分区切换')+' · 心跳 '+Math.ceil(c.lease_expires_in||0)+' s':c.owner||'连接不会自动上电';
 const armsReady=['l','r'].every(p=>c.owned_parts?.includes(p));$('prepare-arms').disabled=!fresh||!lease||locked||c.power_policy!=='retain'||armsReady;$('prepare-arms').textContent=armsReady?'双臂已上电':'双臂上电准备';
 $('lift-preview').disabled=!fresh||locked||previewPending||!state?.waist?.available;
 $('lift-execute').disabled=!fresh||!lease||locked||previewPending||!state?.waist?.available;
 $('gripper-set').disabled=!fresh||!lease||locked;
 for(const card of document.querySelectorAll('.part')){const key=card.dataset.part,p=state?.parts?.[key],invalid=!!p?.out_of_limits?.length,owned=c.owned_parts?.includes(key)||c.owned_part===key;card.classList.toggle('stale',!fresh);const badge=card.querySelector('.part-badge');badge.textContent=invalid?'反馈超限':owned?'已上电':'待命';badge.className='part-badge'+(invalid?' invalid':owned?' on':'');for(const b of card.querySelectorAll('.joint-buttons button'))b.disabled=!fresh||!lease||locked||invalid||controlMode!=='joint';}
 $('control-hint').textContent=!connected?'状态连接中断，控制已禁用':!fresh?'反馈未就绪，等待新鲜状态':config?.read_only?'服务器为只读模式':locked?'命令执行中，完成后可继续':controlMode!=='joint'?'末端模式中仍显示关节反馈；切回关节模式可点动':lease?'点击任意可用关节，按需上电；已有分区保持上电':'接管一次，再点击关节 − / ＋';
 window.updateSpatialControls?.();
 window.updateArmResetControls?.();
}
function buildParts(parts){
 const signature=Object.entries(parts).map(([k,p])=>k+':'+p.names.join(',')).join('|');if(signature===partsSignature)return;partsSignature=signature;$('parts').replaceChildren();
 for(const key of ['l','r','h','b']){const p=parts[key];if(!p)continue;const card=document.createElement('article');card.className='part panel';card.dataset.part=key;card.id='part-'+key;card.innerHTML='<div class="part-heading"><div><h2></h2><small class="part-subtitle"></small></div><span class="part-badge"></span></div><div class="joint-rows"></div><p class="part-note"></p>';card.querySelector('h2').textContent=partLabels[key];card.querySelector('.part-subtitle').textContent=p.dof+' AXES · 角度 / 软限位';
  for(let i=0;i<p.dof;i++){const row=document.createElement('div');row.className='joint-row';row.dataset.axis=i+1;row.innerHTML=`<div class="joint-name">J${i+1}</div><div class="joint-angle"><span>—</span><em>°</em></div><div class="joint-limit"><span></span><div class="track"><i></i></div></div><div class="joint-buttons"><button class="minus" type="button">−</button><button class="plus" type="button">＋</button></div>`;row.title=p.names[i];for(const [cls,sign]of [['minus',-1],['plus',1]]){const button=row.querySelector('.'+cls);button.setAttribute('aria-label',`${partLabels[key]} J${i+1} ${sign>0?'增加':'减少'}`);button.onclick=()=>jog(key,i+1,sign);}card.querySelector('.joint-rows').append(row);}$('parts').append(card);
 }
}
function render(next){
 state=next;lastFrame=performance.now();if(lease&&!state.control.leased)clearLease();buildParts(state.parts||{});
 let axes=0;for(const [key,p]of Object.entries(state.parts||{})){axes+=p.dof;const card=document.querySelector(`[data-part="${key}"]`);if(!card)continue;p.degrees.forEach((q,i)=>{const row=card.querySelector(`[data-axis="${i+1}"]`),lo=p.lower_deg[i],hi=p.upper_deg[i];row.querySelector('.joint-angle span').textContent=q.toFixed(3);row.querySelector('.joint-limit>span').textContent=`${lo.toFixed(0)} ～ ${hi.toFixed(0)}°`;row.querySelector('.track i').style.width=Math.max(0,Math.min(100,(q-lo)/(hi-lo)*100))+'%';row.classList.toggle('outside',q<lo||q>hi);row.title=p.names[i]+` · 软限位 [${lo.toFixed(3)}, ${hi.toFixed(3)}]°`;});card.querySelector('.part-note').textContent=p.out_of_limits.length?'反馈超限：J'+p.out_of_limits.join(' / J')+'，该分区禁止动作':'';}
 $('axis-count').textContent=axes||'—';$('robot-state').textContent=!state.ready?'反馈未就绪':!state.healthy?'反馈异常':state.control.busy?'执行中':'正常';$('health-dot').className='dot'+(state.healthy?' online':'');$('diagnostic').textContent=state.error||state.diagnostics||'—';$('diagnostic').title=$('diagnostic').textContent;$('freshness').textContent=state.ready?'反馈 '+(state.feedback_age_ms??'—')+' ms':'等待反馈';$('powered').textContent=Object.entries({l:1,r:2,b:4,h:8}).filter(([,mask])=>(state.powered_mask||0)&mask).map(([key])=>partLabels[key]).join('、')||'全部下电';
 $('waist-height').textContent=state.waist?.available?state.waist.height_cm.toFixed(1):'—';
 for(const side of ['l','r']){const opening=state.grippers?.[side]?.opening;$('gripper-'+side).textContent=opening==null?'—':opening.toFixed(0);}
 const w=state.waist;if(w?.active&&state.control.busy)$('lift-status').textContent=`正在抬升 ${(w.current_lift_cm||0).toFixed(2)} / ${w.requested_cm} cm · ${w.completed_segments} / ${w.total_segments} 段`;
 for(const key of ['wrist_a','wrist_b']){const card=document.querySelector(`[data-camera="${key}"]`),data=state.cameras?.[key],status=card.querySelector('.camera-status');status.textContent=data?.available?'LIVE · '+data.age_ms+' ms':'等待图像';status.classList.toggle('live',!!data?.available);if(!data?.available){card.querySelector('.camera-placeholder').classList.remove('hidden');card.querySelector('img').style.opacity='.3';}else if(card.querySelector('img').classList.contains('loaded')){card.querySelector('.camera-placeholder').classList.add('hidden');card.querySelector('img').style.opacity='1';}}
 window.renderEndpointProgress?.(state.endpoint_motion);window.renderArmResetProgress?.(state.arm_reset_motion);updateControls();
}
function attachCamera(key,img){
 if(cameraStreams.has(key)){clearTimeout(cameraStreams.get(key).timer);cameraStreams.get(key).stopped=true;}
 const entry={img,timer:null,stopped:false};cameraStreams.set(key,entry);const open=()=>{if(entry.stopped)return;img.src=`/api/cameras/${key}/stream.mjpg?connection=${Date.now()}`;};
 img.onload=()=>{img.classList.add('loaded');img.closest('.camera').querySelector('.camera-placeholder').classList.add('hidden');};
 img.onerror=()=>{img.classList.remove('loaded');img.closest('.camera').querySelector('.camera-placeholder').classList.remove('hidden');clearTimeout(entry.timer);entry.timer=setTimeout(open,2000);};open();
}
function cameras(){for(const key of ['wrist_a','wrist_b'])attachCamera(key,document.querySelector(`[data-camera="${key}"] img`));}
function connectSocket(){
 if(socket){socket.onclose=null;socket.close();}clearTimeout(reconnectTimer);socket=new WebSocket(`${location.protocol==='https:'?'wss:':'ws:'}//${location.host}/ws/state`);
 socket.onopen=async()=>{setConnection(true);log('状态实时连接已建立',false,'network');if(socketOpened){try{config=await api('/api/config');cameras();}catch(e){log('重连后配置读取失败：'+e.message,true,'network');}}socketOpened=true;};
 socket.onmessage=e=>{try{render(JSON.parse(e.data));}catch(error){log('状态显示失败：'+error.message,true,'web');}};
 socket.onclose=event=>{setConnection(false);clearLease();$('robot-state').textContent='连接中断';log('状态连接中断，控制已禁用',true,'network');if(event.code===1008||event.reason==='authentication expired'){$('login-panel').classList.remove('hidden');$('login-error').textContent='认证失效，请重新连接当前服务';return;}reconnectTimer=setTimeout(connectSocket,2000);};socket.onerror=()=>socket.close();
}
async function initialize(retryAfterLogin=false){
 if(initializationTask){try{return await initializationTask;}catch(e){if(!retryAfterLogin)throw e;}}
 const task=(async()=>{config=await api('/api/config');$('login-panel').classList.add('hidden');$('backend').textContent=config.backend==='mock'?'MOCK 模拟':'ROS 真机';$('backend').className='tag '+config.backend;$('step').max=config.max_step_deg;for(const b of document.querySelectorAll('[data-step]'))b.disabled=Number(b.dataset.step)>config.max_step_deg;if(Number($('step').value)>config.max_step_deg)$('step').value=config.max_step_deg;cameras();connectSocket();window.OpsLog?.start();})();
 initializationTask=task;try{return await task;}finally{if(initializationTask===task)initializationTask=null;}
}
async function command(kind,body,label,timeoutMs){
 if(pending||!currentFresh()||!lease)throw Error('请先接管控制并等待新鲜反馈');pending=true;updateControls();
 try{let job=await api('/api/control/'+kind,'POST',body);const deadline=Date.now()+(timeoutMs??(kind==='lift'?6000000:kind==='jog'?900000:180000));while(['queued','running'].includes(job.status)){if(Date.now()>deadline)throw Error('命令等待超时，请停止并检查反馈');await new Promise(r=>setTimeout(r,150));job=await api('/api/jobs/'+job.id);}if(job.status!=='succeeded')throw Error(job.error||'命令未完成');
  if(kind==='lift')$('lift-status').textContent=`抬升完成：${job.result.measured_lift_cm.toFixed(2)} cm · ${job.result.segment_count} 段 · 躯干已下电`;
  if(kind==='gripper')$('gripper-status').textContent='开口命令已下发；以实际夹爪状态为准。';toast(label+'：完成');return job;
 }catch(e){if(kind==='lift'){$('lift-status').textContent=e.message;$('lift-status').classList.add('error');}throw e;}finally{pending=false;updateControls();}
}
function runCommand(kind,body,label,timeout){return command(kind,body,label,timeout).catch(e=>toast(e.message,true));}
function jog(part,axis,sign){const step=Number($('step').value),speed=Number($('speed').value);if(!Number.isFinite(step)||step<1||step>config.max_step_deg)return toast('步长应为 1～'+config.max_step_deg+'°',true);if(!Number.isFinite(speed)||speed<.1||speed>5)return toast('速度应为 0.1～5%',true);window.invalidateEndpoint?.('关节已调整，需要重新规划');runCommand('jog',{part,axis,delta_deg:sign*step,speed_scale:speed/100},`${partLabels[part]} J${axis} ${sign>0?'+':'−'}${step}°`);}
$('login-form').onsubmit=async e=>{e.preventDefault();$('connect-button').disabled=true;$('login-error').textContent='';try{await api('/api/session','POST',{token:$('token').value});$('token').value='';await initialize(true);}catch(e){$('login-error').textContent=e.message;}finally{$('connect-button').disabled=false;}};
$('acquire').onclick=async()=>{try{if(lease){await api('/api/control/lease','DELETE');clearLease();toast('已释放控制，等待所有会话分区下电');}else{lease=await api('/api/control/lease','POST',{owner:'网页控制台',automatic_power:true,power_policy:'retain'});toast('已接管，按需上电并保持；可准备双臂');}updateControls();}catch(e){toast(e.message,true);}};
$('prepare-arms').onclick=()=>runCommand('prepare-arms',undefined,'双臂上电准备（未发送运动）',30000);
$('stop').onclick=async()=>{try{await api('/api/control/stop','POST');clearLease();window.invalidateEndpoint?.('已停止，请重新规划');toast('已请求停止并下电');}catch(e){toast('停止请求未确认：'+e.message,true);}};
$('gripper-set').onclick=()=>{const opening=Number($('gripper-opening').value);if(!$('gripper-opening').value.trim()||!Number.isFinite(opening)||opening<0||opening>100)return toast('夹爪开口应为 0～100%',true);runCommand('gripper',{part:$('gripper-side').value,opening},'夹爪开口 '+opening+'%');};
function liftArguments(){const height=Number($('lift-cm').value),speed=Number($('lift-speed').value);if(!Number.isFinite(height)||height<1||height>30)throw Error('抬升量应为 1～30 cm');if(!Number.isFinite(speed)||speed<.1||speed>2)throw Error('抬升速度应为 0.1～2%');return {height_cm:height,speed_scale:speed/100};}
$('lift-preview').onclick=async()=>{previewPending=true;updateControls();$('lift-status').textContent='正在检查完整抬升路径…';try{const p=await api('/api/waist/preview','POST',liftArguments());$('lift-status').textContent=`路径检查通过：+${p.height_cm} cm · ${p.segment_count} 段`;log($('lift-status').textContent,false,'waist');}catch(e){$('lift-status').textContent=e.message;toast(e.message,true);}finally{previewPending=false;updateControls();}};
$('lift-execute').onclick=()=>{try{window.invalidateEndpoint?.('腰部抬升后需要重新规划');runCommand('lift',liftArguments(),'腰部整体抬升');}catch(e){toast(e.message,true);}};
for(const [attribute,input]of [['opening','gripper-opening'],['height','lift-cm'],['step','step']]){const buttons=document.querySelectorAll('[data-'+attribute+']');for(const b of buttons)b.onclick=()=>{$(input).value=b.dataset[attribute];for(const other of buttons)other.classList.toggle('selected',other===b);};$(input).oninput=()=>{for(const b of buttons)b.classList.toggle('selected',Number(b.dataset[attribute])===Number($(input).value));};}
setInterval(async()=>{if(!lease||!currentFresh()||document.hidden||heartbeatPending)return;heartbeatPending=true;try{await api('/api/control/heartbeat','POST');}catch(e){clearLease();toast('控制心跳中断：'+e.message,true);}finally{heartbeatPending=false;}},1000);
setInterval(()=>{if(connected&&performance.now()-lastFrame>1500){$('robot-state').textContent='反馈超时';updateControls();}},400);
document.addEventListener('visibilitychange',()=>{if(document.hidden&&lease){api('/api/control/lease','DELETE').catch(()=>{});clearLease();log('页面进入后台，已释放控制',false,'control');}});
window.addEventListener('pagehide',()=>{if(lease)fetch('/api/control/lease',{method:'DELETE',headers:{'X-Control-Lease':lease.id},keepalive:true}).catch(()=>{});});
initialize().catch(()=>{});

for(const button of document.querySelectorAll('[data-jump]'))button.onclick=()=>{const target=button.dataset.jump==='lift'?document.querySelector('.lift-panel'):$('part-'+button.dataset.jump);if(target){const sidebar=document.querySelector('.control-sidebar');if(innerWidth>760)sidebar.scrollTo({top:target.offsetTop-sidebar.offsetTop-document.querySelector('.sidebar-settings').offsetHeight-8,behavior:'smooth'});else target.scrollIntoView({behavior:'smooth',block:'center'});}};
