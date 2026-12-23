/* Model-bound ready pose. Preview is read-only; one execution covers all segments. */
(() => {
 'use strict';
 let definition=null,plan=null,expires=0,loading=false,loadedAt=-5000,planning=false,executing=false,activePlan=null;
 const status=(text,error=false)=>{$('ar-status').textContent=text;$('ar-status').classList.toggle('error',error);};
 function invalidate(message){plan=null;expires=0;$('ar-confirm').checked=false;$('ar-confirm').disabled=true;if(message)status(message);}
 window.invalidateArmReset=invalidate;
 async function load(){
  if(loading||definition||!config?.arm_reset_available||performance.now()-loadedAt<5000)return;
  loading=true;loadedAt=performance.now();
  try{definition=await api('/api/arm-reset/preset');$('ar-angles').textContent=['l','r'].map(p=>`${partLabels[p]} J1～J7：\n[ ${definition.targets_deg[p].join(', ')} ] °`).join('\n');draw();}
  catch(e){status('准备位读取失败：'+e.message,true);}finally{loading=false;}
 }
 function draw(){
  const canvas=$('ar-path'),ctx=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
  ctx.clearRect(0,0,w,h);ctx.fillStyle='#f7fafc';ctx.fillRect(0,0,w,h);
  if(!definition)return;
  const stages=plan?.stages||['l','r'].map(part=>({part,target_geometry:definition.target_geometry[part],segments:[]}));
  const points=stages.flatMap(s=>[...(s.start_geometry?.points_mm||[]),...s.target_geometry.points_mm,...s.segments.flatMap(seg=>seg.tcp_path_mm)]);
  const views=[{label:'正面 · YZ',axes:[1,2],sign:-1},{label:'侧面 · XZ',axes:[0,2],sign:1}];
  views.forEach((v,n)=>{
   const left=n*w/2+17,top=38,vw=w/2-34,vh=h-62,ax=v.axes[0];
   const xs=points.map(p=>p[ax]*v.sign),zs=points.map(p=>p[2]);
   const xmin=Math.min(...xs)-40,xmax=Math.max(...xs)+40,zmin=Math.min(...zs)-40,zmax=Math.max(...zs)+40;
   const scale=Math.min(vw/(xmax-xmin),vh/(zmax-zmin)),cx=(xmin+xmax)/2,cz=(zmin+zmax)/2;
   const project=p=>[left+vw/2+(p[ax]*v.sign-cx)*scale,top+vh/2-(p[2]-cz)*scale];
   ctx.fillStyle='#50667b';ctx.font='19px sans-serif';ctx.fillText(v.label,left,24);
   ctx.strokeStyle='#e1e9f0';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(left,top+vh);ctx.lineTo(left+vw,top+vh);ctx.stroke();
   function line(ps,color,width,dashed=false){if(!ps.length)return;ctx.beginPath();ps.forEach((p,i)=>{const xy=project(p);i?ctx.lineTo(...xy):ctx.moveTo(...xy);});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dashed?[6,5]:[]);ctx.stroke();ctx.setLineDash([]);}
   for(const stage of stages){const color=stage.part==='l'?'#1879b2':'#d28a20';
    if(stage.start_geometry)line(stage.start_geometry.points_mm,color+'80',3,true);
    line(stage.segments.flatMap(seg=>seg.tcp_path_mm),color+'95',2);
    line(stage.target_geometry.points_mm,color,5);
    for(const p of stage.target_geometry.points_mm){const xy=project(p);ctx.beginPath();ctx.arc(...xy,4,0,2*Math.PI);ctx.fillStyle=color;ctx.fill();}
   }
  });
 }
 window.updateArmResetControls=()=>{
  load();const c=state?.control||{},fresh=currentFresh(),locked=pending||previewPending||planning||executing||c.busy||c.stopping;
  const selected=$('ar-selection').value==='both'?['l','r']:[$('ar-selection').value];
  const invalid=selected.some(p=>state?.parts?.[p]?.out_of_limits?.length);
  if(plan&&!executing){
   if(performance.now()>=expires)invalidate('预览已超过 45 秒，请重新预览。');
   else if(fresh&&!c.busy){const q=Object.fromEntries(Object.values(state.parts).flatMap(p=>p.names.map((name,i)=>[name,p.degrees[i]*Math.PI/180])));
    if(Object.keys(q).length!==Object.keys(plan.start_positions_rad).length||Object.entries(plan.start_positions_rad).some(([n,x])=>q[n]===undefined||Math.abs(q[n]-x)>.2*Math.PI/180+1e-8))invalidate('实际起点已变化，请重新预览准备位路径。');
   }
  }
  $('ar-preview').disabled=!fresh||locked||!definition||invalid;
  $('ar-selection').disabled=locked;$('ar-speed').disabled=locked;
  $('ar-confirm').disabled=!plan||locked;
  $('ar-execute').disabled=!fresh||!lease||locked||!plan||!$('ar-confirm').checked||invalid||config?.read_only;
  if(config&&!config.arm_reset_available&&!planning&&!executing)status('准备位未就绪：'+(config.arm_reset_error||'服务未更新'),true);
 };
 window.renderArmResetProgress=report=>{if(executing&&report?.plan_id===activePlan&&report.phase==='running')status(`${partLabels[report.current_part]||'手臂'}复位中 · 已到位 ${report.completed_segments} / ${report.segment_count} 段`);};
 $('ar-selection').onchange=()=>{invalidate('复位范围已变化，请重新预览。');draw();updateControls();};
 $('ar-confirm').onchange=()=>updateControls();
 $('ar-preview').onclick=async()=>{
  invalidate();planning=true;previewPending=true;updateControls();status('正在检查整条准备位路径…');
  try{plan=await api('/api/arm-reset/preview','POST',{selection:$('ar-selection').value});expires=performance.now()+plan.expires_seconds*1000;
   $('ar-plan-info').textContent=`${plan.segment_count} 段 · 每关节 ≤${plan.max_segment_joint_deg}° · 每段法兰位移 ≤${plan.max_segment_distance_mm} mm · base_link`;
   $('ar-details').open=true;draw();status(plan.segment_count?`路径检查通过：${plan.segment_count} 段。审阅后确认现场空间，再点击复位。`:'所选手臂已在准备位容差内，无需运动。');
  }catch(e){invalidate();status(e.message,true);toast(e.message,true);}finally{planning=false;previewPending=false;updateControls();}
 };
 $('ar-execute').onclick=async()=>{
  if(!plan||!$('ar-confirm').checked)return;
  const speed=Number($('ar-speed').value);if(!Number.isFinite(speed)||speed<.1||speed>2)return toast('准备位速度应为 0.1～2%',true);
  const current=plan;executing=true;activePlan=current.id;window.invalidateEndpoint?.('手臂准备位执行后需要重新规划');
  try{const job=await command('arm-reset',{plan_id:current.id,confirmed:true,speed_scale:speed/100},'手臂姿态复位',(current.execution_timeout_seconds+10)*1000),result=job.result;
   status(`准备位实际到位 · ${result.completed_segments} / ${result.segment_count} 段 · 已下电`);
  }catch(e){status(e.message,true);toast(e.message,true);}finally{executing=false;activePlan=null;invalidate();updateControls();}
 };
 setInterval(()=>{if(plan&&!executing&&performance.now()>=expires){invalidate('预览已超过 45 秒，请重新预览。');updateControls();}},500);
})();
