"use strict";
let autoPlan=null,autoRun=null,autoHeartbeat=null,autoBusy=false,autoCamera=null,autoMode=null,autoPolling=false,autoRevision=-1;
window.calibrationAutoBusy=false;
const autoInputIDs=['auto-amplitude','auto-step','auto-speed','auto-settle','auto-train','auto-validation','auto-action','auto-return'];
function autoMessage(text,error=false){$('auto-message').textContent=text;$('auto-message').className=error?'error':'success';}
function invalidateAutoPlan(){autoPlan=null;$('auto-badge').textContent='待预览';$('auto-badge').className='badge';$('auto-confirm').checked=false;$('auto-plan-summary').textContent='配置已变化，请重新生成预览。';updateAutomationControls();}
window.updateAutomationControls=function(){
 const running=!!autoRun?.running;window.calibrationAutoBusy=running;
 if(camera()!==autoCamera){autoCamera=camera();$('auto-amplitude').value=camera()==='head'?'10':'12';const holder=$('auto-axes');holder.replaceChildren();for(const axis of(camera()==='head'?[1,2,3]:[5,6,7])){const label=document.createElement('label'),input=document.createElement('input');input.type='checkbox';input.value=axis;input.checked=true;input.onchange=invalidateAutoPlan;label.append(input,document.createTextNode('J'+axis));holder.append(label);}autoPlan=null;}
 if(mode()!==autoMode){autoMode=mode();$('auto-action').value=mode()==='handeye'?'handeye':'validate_intrinsics';autoPlan=null;}
 const valid=connected&&active&&mode()!=='depth'&&!active.samples.length&&!locked&&!solving&&!running&&!autoBusy;
 $('auto-preview').disabled=!valid;$('auto-start').disabled=!valid||!autoPlan||autoPlan.session_id!==active?.id||!$('auto-confirm').checked;
 $('auto-stop').disabled=!running;
 $('auto-solve-existing').disabled=!connected||!active||mode()==='depth'||locked||solving||running||autoBusy||(active?.counts.train||0)<12||(active?.counts.validation||0)<3;
 for(const id of [...autoInputIDs,'auto-confirm'])$(id).disabled=running||autoBusy;
 document.querySelectorAll('#auto-axes input').forEach(i=>i.disabled=running||autoBusy);
 const action=$('auto-action');for(const option of action.options)option.disabled=(mode()==='handeye')!==(option.value==='handeye');
};
function renderAutoPlan(plan){autoPlan=plan;$('auto-badge').textContent='预览通过 · 待确认';$('auto-badge').className='badge ok';const t=plan.trajectory;$('auto-plan-summary').textContent=`${labels[plan.camera]} · ${t.mount} / ${t.part} · ${t.sample_count} 个采样姿态（${plan.spec.training} 训练 + ${plan.spec.validation} 独立验证）· ${t.command_count} 次单轴小步 · 幅度 ±${plan.spec.amplitude_deg}° · 速度 ${(plan.spec.speed_scale*100).toFixed(1)}% · 预览 5 分钟有效。${t.checks}`;
 $('auto-pose-table').replaceChildren();for(const p of t.poses){const row=document.createElement('tr');row.append(cell(p.index+1),cell(p.role==='train'?'训练':p.role==='validation'?'独立验证':'返回起点'),cell(p.target_deg.map(v=>v.toFixed(2)).join(' / ')));$('auto-pose-table').append(row);}
 $('auto-plan-json').textContent=JSON.stringify({origin_deg:t.origin_deg,effective_step_deg:t.effective_step_deg,mount_bounds_m:t.mount_bounds_m,steps:t.steps},null,2);$('auto-plan-details').open=true;$('auto-confirm').checked=false;updateAutomationControls();}
function renderAutoState(data){const wasRunning=!!autoRun?.running;autoRun=data;const run=data.run;window.calibrationAutoBusy=!!data.running;
 if(run){$('auto-badge').textContent=run.status;$('auto-badge').className='badge '+(run.status==='completed'?'ok':run.status==='failed'||run.status==='cancelled'?'bad':'');$('auto-progress').max=run.plan.trajectory.sample_count;$('auto-progress').value=run.samples_done;$('auto-events').textContent=run.events.map(e=>`${new Date(e.time*1000).toLocaleTimeString()} ${e.message}${e.pose_index?' / 姿态 '+e.pose_index:''}${e.role?' / '+e.role:''}`).join('\n');autoMessage(`${run.stage} · 已采 ${run.samples_done}/${run.plan.trajectory.sample_count} · 单步 ${run.steps_done}/${run.plan.trajectory.command_count}${run.error?' · '+run.error:''}`,!!run.error);
  if(!data.running){autoHeartbeat=null;if(wasRunning)autoPlan=null;}
 }
 updateControls();
}
$('auto-confirm').onchange=updateAutomationControls;for(const id of autoInputIDs)$(id).addEventListener('change',invalidateAutoPlan);
$('auto-preview').onclick=async()=>{if(autoBusy)return;autoBusy=true;updateAutomationControls();try{const request={session_id:active.id,axes:[...document.querySelectorAll('#auto-axes input:checked')].map(e=>Number(e.value)),amplitude_deg:Number($('auto-amplitude').value),step_deg:Number($('auto-step').value),speed_scale:Number($('auto-speed').value)/100,training:Number($('auto-train').value),validation:Number($('auto-validation').value),settle_seconds:Number($('auto-settle').value),action:$('auto-action').value,method:$('method').value,reverse:$('reverse').checked,return_to_start:$('auto-return').checked};autoMessage('正在读取实际反馈、检测棋盘并检查全部中间目标…');renderAutoPlan(await api('/api/automation/preview','POST',request));autoMessage('预览完成，尚未上电或运动。展开检查目标，确认现场条件并勾选“已审阅下方轨迹”后，才能点击开始。');}catch(e){autoPlan=null;$('auto-confirm').checked=false;$('auto-badge').textContent='预览未通过';$('auto-badge').className='badge bad';autoMessage(e.message,true);}finally{autoBusy=false;updateAutomationControls();}};
$('auto-start').onclick=async()=>{if(autoBusy||!autoPlan)return;autoBusy=true;updateAutomationControls();try{const data=await api('/api/automation/start','POST',{plan_id:autoPlan.id,confirmed:$('auto-confirm').checked});autoHeartbeat=data.heartbeat_token;renderAutoState({running:true,run:data.run});autoRevision=active.revision;}catch(e){autoMessage(e.message,true);}finally{autoBusy=false;updateAutomationControls();}};
$('auto-stop').onclick=async()=>{try{renderAutoState(await api('/api/automation/stop','POST',{source:'button'}));}catch(e){autoMessage(e.message,true);}};
$('auto-solve-existing').onclick=()=>{const button=document.querySelector(`[data-action="${$('auto-action').value}"]`);if(button&&!button.disabled){autoMessage('使用已保存样本离线求解，不上电或移动；结果仍需通过验证。');button.click();}};
async function autoPoll(){if(!connected||autoPolling)return;autoPolling=true;try{const data=autoHeartbeat?await api('/api/automation/heartbeat','POST',{heartbeat_token:autoHeartbeat}):await api('/api/automation');renderAutoState(data);if(data.run&&active?.id===data.run.session_id){const s=await api('/api/sessions/'+active.id);if(s.revision!==autoRevision||(!data.running&&s.result)){autoRevision=s.revision;renderSession(s);if(!data.running)await loadList();}}}catch(e){if(autoRun?.running)autoMessage('自动流程连接异常：'+e.message+'；心跳中断将停止运动。',true);}finally{autoPolling=false;}}
setInterval(autoPoll,1000);setInterval(updateAutomationControls,500);
function stopOnLeave(source){if(autoRun?.running&&autoHeartbeat){autoHeartbeat=null;const body=new Blob([JSON.stringify({source})],{type:'application/json'});navigator.sendBeacon('/api/automation/stop',body);}}
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopOnLeave('page_hidden');});window.addEventListener('pagehide',()=>stopOnLeave('page_closed'));
updateAutomationControls();
