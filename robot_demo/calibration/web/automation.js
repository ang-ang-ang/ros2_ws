"use strict";
let autoPlan=null,autoRun=null,autoHeartbeat=null,autoBusy=false,autoCamera=null,autoMode=null,autoPolling=false,autoRevision=-1;
let autoStrategy=null;
let autoContext=null,autoPanelState='idle',autoDisplayedRun=null,autoPollGeneration=0;
window.calibrationAutoBusy=false;
const autoInputIDs=['auto-amplitude','auto-step','auto-speed','auto-settle','auto-train','auto-validation','auto-action','auto-return','auto-strategy','auto-grid'];
const autoStatusLabels={starting:'准备中',running:'采集中',solving:'求解中',completed:'已完成',needs_review:'结果需检查',cancelled:'已取消',failed:'执行失败'};
function autoMessage(text,error=false){$('auto-message').textContent=text;$('auto-message').className=error?'error':'success';}
function resetAutoPanel(){
 autoPlan=null;autoPanelState='idle';autoDisplayedRun=null;$('auto-confirm').checked=false;
 $('auto-badge').textContent=active?'待预览':'未建立会话';$('auto-badge').className='badge';
 $('auto-progress').max=1;$('auto-progress').value=0;
 $('auto-plan-summary').textContent='当前会话尚未生成轨迹预览。';$('auto-pose-table').replaceChildren();$('auto-plan-json').textContent='';
 $('auto-events').textContent='当前会话尚未执行自动任务。';
 autoMessage(active?'请先生成当前姿态的轨迹预览，再审阅轨迹并确认启动。':'先建立一个空的彩色内参或安装外参会话。');
}
function invalidateAutoPlan(){
 autoPlan=null;autoPanelState='preview_needed';$('auto-badge').textContent='待预览';$('auto-badge').className='badge';
 $('auto-confirm').checked=false;$('auto-plan-summary').textContent='配置已变化，请重新生成预览。';
 autoMessage('配置已变化，需要重新生成轨迹预览。');updateAutomationControls();
}
window.updateAutomationControls=function(){
 const running=!!autoRun?.running;window.calibrationAutoBusy=running;
 const strategy=$('auto-strategy').value;
 if(strategy!==autoStrategy){autoStrategy=strategy;autoPlan=null;$('auto-confirm').checked=false;$('auto-amplitude').value=strategy==='adaptive'?'30':camera()==='head'?'10':'12';$('auto-amplitude').max=strategy==='adaptive'?'45':'20';$('auto-step').value=strategy==='adaptive'?'4':'2';$('auto-speed').value=strategy==='adaptive'?'3':'1';}
 $('auto-amplitude-label').textContent=strategy==='adaptive'?'各轴活动半径上限 · °':'各轴相对起点幅度 · ±°';
 $('adaptive-options').classList.toggle('hidden',strategy!=='adaptive');$('auto-grid-wrap').classList.toggle('hidden',strategy!=='adaptive');
 const context=(active?.id||'new')+':'+camera()+':'+mode();
 if(context!==autoContext){autoContext=context;resetAutoPanel();}
 if(camera()!==autoCamera){
  autoCamera=camera();$('auto-amplitude').value=strategy==='adaptive'?'30':camera()==='head'?'10':'12';
  const holder=$('auto-axes');holder.replaceChildren();
  for(const axis of(camera()==='head'?[1,2,3]:[5,6,7])){
   const label=document.createElement('label'),input=document.createElement('input');input.type='checkbox';input.value=axis;input.checked=true;
   input.onchange=invalidateAutoPlan;label.append(input,document.createTextNode('J'+axis));holder.append(label);
  }
  autoPlan=null;
 }
 if(mode()!==autoMode){autoMode=mode();$('auto-action').value=mode()==='handeye'?'handeye':'validate_intrinsics';autoPlan=null;}
 let blocker='';
 if(!connected)blocker='请先连接标定服务。';
 else if(!active)blocker='先建立空的彩色内参或安装外参会话。';
 else if(mode()==='depth')blocker='此模式用于单独深度验证；自动采样支持彩色内参或安装外参会话。';
 else if(running)blocker='自动任务正在执行；停止任务前不能再次预览或启动。';
 else if(solving)blocker='后台正在求解，请等待结束。';
 else if(autoBusy||locked)blocker='正在处理当前请求，请稍候。';
 else if(active.samples.length)blocker=`当前会话已有 ${active.samples.length} 个样本；重新自动采集需要新建空会话。已采数据可保留并求解。`;
 const valid=!blocker;
 const matchingPlan=!!autoPlan&&autoPlan.session_id===active?.id;
 const expired=matchingPlan&&Date.now()/1000>autoPlan.expires;
 $('auto-preview').disabled=!valid;
 $('auto-start').disabled=!valid||!matchingPlan||expired||!$('auto-confirm').checked;
 $('auto-stop').disabled=!running;
 $('auto-solve-existing').disabled=!connected||!active||mode()==='depth'||locked||solving||running||autoBusy||(active?.counts.train||0)<12||(active?.counts.validation||0)<3;
 for(const id of [...autoInputIDs,'auto-confirm'])$(id).disabled=running||autoBusy;
 document.querySelectorAll('#auto-axes input').forEach(i=>i.disabled=running||autoBusy);
 document.querySelectorAll('[data-auto-speed]').forEach(i=>i.disabled=running||autoBusy);
 window.renderAdaptiveCoverage?.(autoPlan,autoRun?.run&&active&&autoRun.run.session_id===active.id?autoRun.run:null);
 const action=$('auto-action');for(const option of action.options)option.disabled=(mode()==='handeye')!==(option.value==='handeye');
 $('auto-eligibility').textContent=blocker||(expired?'轨迹预览已超过 5 分钟，请重新生成。':!matchingPlan?'尚无有效预览，请先点击“① 生成轨迹预览”。':!$('auto-confirm').checked?'预览已通过；审阅轨迹并勾选“已审阅下方轨迹”后才能启动。':'当前预览已确认，可以启动；将实际移动机器人。');
};
function renderAutoPlan(plan){
 autoPlan=plan;autoPanelState='preview';$('auto-badge').textContent='预览通过 · 待确认';$('auto-badge').className='badge ok';
 const t=plan.trajectory;$('auto-plan-summary').textContent=t.strategy==='adaptive'?`${labels[plan.camera]} · 自适应 ${plan.spec.grid_size}×${plan.spec.grid_size} · ${t.sample_count} 张预算 · 最大 ${t.command_count} 控制步 · 动态速度上限 ${(plan.spec.speed_scale*100).toFixed(1)}% · 候选示意并非固定执行轨迹。${t.checks}`:`${labels[plan.camera]} · ${t.mount} / ${t.part} · ${t.sample_count} 个采样姿态（${plan.spec.training} 训练 + ${plan.spec.validation} 独立验证）· ${t.command_count} 次单轴小步 · 幅度 ±${plan.spec.amplitude_deg}° · 速度 ${(plan.spec.speed_scale*100).toFixed(1)}% · 预览 5 分钟有效。${t.checks}`;
 $('auto-pose-table').replaceChildren();
 for(const p of t.poses){const row=document.createElement('tr');row.append(cell(p.index+1),cell(p.role==='train'?'训练':p.role==='validation'?'独立验证':p.role==='probe'?'学习响应':'返回起点'),cell(p.target_deg.map(v=>v.toFixed(2)).join(' / ')));$('auto-pose-table').append(row);}
 $('auto-plan-json').textContent=JSON.stringify({origin_deg:t.origin_deg,effective_step_deg:t.effective_step_deg,mount_bounds_m:t.mount_bounds_m,steps:t.steps,adaptive:t.adaptive},null,2);
 $('auto-plan-details').open=true;$('auto-confirm').checked=false;updateAutomationControls();
}
function autoEventText(run){return (run.events||[]).map(e=>`${new Date(e.time*1000).toLocaleTimeString()} ${e.message}${e.pose_index?' / 姿态 '+e.pose_index:''}${e.role?' / '+e.role:''}`).join('\n');}
function renderAutoHistory(data){
 const run=data.run,show=!!run&&!data.running;$('auto-history').classList.toggle('hidden',!show);
 if(!show)return;
 const name=run.session_id===active?.id?(active.config.name+' · 当前会话'):'其他会话 '+run.session_id.slice(0,8);
 $('auto-history-summary').textContent=`历史任务 · ${name} · ${new Date(run.created*1000).toLocaleString()} · ${autoStatusLabels[run.status]||run.status} · 已采 ${run.samples_done}/${run.plan.trajectory.sample_count}${run.error?' · '+run.error:''}。该记录不影响当前预览。`;
 $('auto-history-events').textContent=autoEventText(run);
}
function paintAutoRun(data){
 const run=data.run;$('auto-badge').textContent=autoStatusLabels[run.status]||run.status;
 $('auto-badge').className='badge '+(run.status==='completed'?'ok':run.status==='failed'||run.status==='cancelled'?'bad':'');
 $('auto-progress').max=run.plan.trajectory.sample_count;$('auto-progress').value=run.samples_done;
 $('auto-events').textContent=autoEventText(run);
 const prefix=run.session_id===active?.id?'':'其他会话 '+run.session_id.slice(0,8)+' · ';
 autoMessage(`${prefix}${run.stage} · 已采 ${run.samples_done}/${run.plan.trajectory.sample_count} · 单步 ${run.steps_done}/${run.plan.trajectory.command_count}${run.error?' · '+run.error:''}`,!!run.error);
}
function renderAutoState(data){
 autoRun=data;window.calibrationAutoBusy=!!data.running;
 if(!data.running)autoHeartbeat=null;
 renderAutoHistory(data);
 window.renderAdaptiveCoverage?.(autoPlan,data.run?.session_id===active?.id?data.run:null);
 // A restored terminal record is history. Only a run observed live may replace
 // this page's preview/validation message when it finishes.
 if(data.run&&data.running){autoPanelState='run';autoDisplayedRun=data.run.id;paintAutoRun(data);}
 else if(data.run&&autoPanelState==='run'&&autoDisplayedRun===data.run.id){
  if(data.run.session_id===active?.id){autoPanelState='finished';autoPlan=null;paintAutoRun(data);}
  else resetAutoPanel();
 }
 updateControls();
}
$('auto-confirm').onchange=updateAutomationControls;
for(const id of autoInputIDs)$(id).addEventListener('change',invalidateAutoPlan);
$('auto-preview').onclick=async()=>{
 if(autoBusy)return;autoBusy=true;autoPanelState='preview_pending';updateAutomationControls();
 try{
  const request={session_id:active.id,strategy:$('auto-strategy').value,grid_size:Number($('auto-grid').value),axes:[...document.querySelectorAll('#auto-axes input:checked')].map(e=>Number(e.value)),amplitude_deg:Number($('auto-amplitude').value),step_deg:Number($('auto-step').value),speed_scale:Number($('auto-speed').value)/100,training:Number($('auto-train').value),validation:Number($('auto-validation').value),settle_seconds:Number($('auto-settle').value),action:$('auto-action').value,method:$('method').value,reverse:$('reverse').checked,return_to_start:$('auto-return').checked};
  autoMessage('正在读取实际反馈、检测棋盘并检查全部中间目标…');renderAutoPlan(await api('/api/automation/preview','POST',request));
  autoMessage('预览完成，尚未上电或运动。展开检查目标，确认现场条件并勾选“已审阅下方轨迹”后，才能点击开始。');
 }catch(e){
  autoPlan=null;autoPanelState='preview_error';$('auto-confirm').checked=false;
  $('auto-badge').textContent='预览未通过';$('auto-badge').className='badge bad';autoMessage(e.message,true);
 }finally{autoBusy=false;updateAutomationControls();}
};
$('auto-start').onclick=async()=>{
 if(autoBusy||!autoPlan)return;autoBusy=true;autoPollGeneration++;updateAutomationControls();
 try{
  const data=await api('/api/automation/start','POST',{plan_id:autoPlan.id,confirmed:$('auto-confirm').checked});
  autoPollGeneration++;autoHeartbeat=data.heartbeat_token;renderAutoState({running:true,run:data.run});autoRevision=active.revision;
 }catch(e){autoMessage(e.message,true);}
 finally{autoBusy=false;updateAutomationControls();}
};
$('auto-stop').onclick=async()=>{try{renderAutoState(await api('/api/automation/stop','POST',{source:'button'}));}catch(e){autoMessage(e.message,true);}};
$('auto-solve-existing').onclick=()=>{const button=document.querySelector(`[data-action="${$('auto-action').value}"]`);if(button&&!button.disabled){autoMessage('使用已保存样本离线求解，不上电或移动；结果仍需通过验证。');button.click();}};
async function autoPoll(){
 if(!connected||autoPolling||(autoBusy&&!autoRun?.running))return;
 autoPolling=true;const generation=autoPollGeneration,wasRunning=!!autoRun?.running;
 try{
  const data=autoHeartbeat?await api('/api/automation/heartbeat','POST',{heartbeat_token:autoHeartbeat}):await api('/api/automation');
  if(generation!==autoPollGeneration)return;
  renderAutoState(data);
  if(data.run&&active?.id===data.run.session_id&&(data.running||wasRunning)){
   const sessionID=active.id,s=await api('/api/sessions/'+sessionID);
   if(active?.id!==sessionID)return;
   if(s.revision!==autoRevision||(!data.running&&s.result)){autoRevision=s.revision;renderSession(s);if(!data.running)await loadList();}
  }
 }catch(e){if(autoRun?.running)autoMessage('自动流程连接异常：'+e.message+'；心跳中断将停止运动。',true);}
 finally{autoPolling=false;}
}
setInterval(autoPoll,1000);setInterval(updateAutomationControls,500);
function stopOnLeave(source){if(autoRun?.running&&autoHeartbeat){autoHeartbeat=null;const body=new Blob([JSON.stringify({source})],{type:'application/json'});navigator.sendBeacon('/api/automation/stop',body);}}
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopOnLeave('page_hidden');});window.addEventListener('pagehide',()=>stopOnLeave('page_closed'));
updateAutomationControls();
