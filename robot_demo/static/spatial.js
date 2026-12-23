"use strict";
(()=>{
let frame=null,point=null,pixel=null,plan=null,plannedAt=0,planning=false,endpoint=null,reading=false,lastRead=0,generation=0;
let fallback=false,lastImageAt=0,lastSensorError='',lastSensorLog=0,pixelSpace='color',viewRevision=0;
const frameTimes=[];
const inputs=['ep-part','ep-frame','ep-x','ep-y','ep-z','ep-tx','ep-ty','ep-tz','ep-orientation','ep-roll','ep-pitch','ep-yaw'];
const moveValues={relative:[0,0,1],absolute:null};
const fixed=(v,d=2)=>v.map(x=>Number(x).toFixed(d)).join(', ');
const number=id=>{const raw=$(id).value,n=Number(raw);if(!raw.trim()||!Number.isFinite(n))throw Error('请输入有效数字：'+id);return n;};
const triple=prefix=>['x','y','z'].map(a=>number(prefix+a));
function status(text,error=false){$('ep-status').textContent=text;$('ep-status').classList.toggle('error',error);}
function failure(error){status(error.message,true);toast(error.message,true);}
window.invalidateEndpoint=reason=>{generation++;plan=null;$('ep-confirm').checked=false;$('ep-path').classList.add('path-stale');$('ep-segments').classList.add('path-stale');$('ep-target').textContent='待重新规划';$('ep-target-rpy').textContent='RPY —';$('ep-plan-summary').textContent=reason||'参数已变化，请重新规划';if(reason)status(reason);window.updateSpatialControls?.();};
function sameStart(){if(!plan||!state?.parts)return false;for(const p of Object.values(state.parts))for(let i=0;i<p.names.length;i++){const value=plan.start_positions_rad[p.names[i]];if(value===undefined||Math.abs(value-p.degrees[i]*Math.PI/180)>.2*Math.PI/180)return false;}return true;}
window.updateSpatialControls=()=>{
 const fresh=currentFresh(),busy=planning||pending||state?.control?.busy||state?.control?.stopping,valid=!!plan&&plan.executable&&Date.now()-plannedAt<45000&&sameStart();
 $('ep-preview').disabled=!fresh||busy||!config?.endpoint_available||controlMode!=='endpoint';
 $('ep-execute').disabled=!fresh||busy||!lease||!valid||!$('ep-confirm').checked||controlMode!=='endpoint';$('ep-confirm').disabled=!valid||busy;
 $('ep-use-point').disabled=!point||busy;$('ep-fill-current').disabled=!endpoint||busy;
 for(const id of inputs)$(id).disabled=!!busy;for(const b of document.querySelectorAll('[data-ep-mode]'))b.disabled=!!busy;
 $('ep-path').classList.toggle('path-stale',!plan||!valid);
 if(plan&&!valid&&!busy){$('ep-confirm').checked=false;status(Date.now()-plannedAt>=45000?'规划已超过 45 秒，请重新规划':'实际起点已变化，请重新规划',true);}
};
for(const id of inputs)$(id).addEventListener('input',()=>{window.invalidateEndpoint('目标或工具参数已变化，请重新规划');if(id==='ep-part'){endpoint=null;lastRead=0;$('ep-start').textContent='等待末端反馈';$('ep-start-rpy').textContent='RPY —';}else showCurrent();});
$('ep-confirm').onchange=()=>window.updateSpatialControls();
function toolCurrent(){if(!endpoint)throw Error('等待实际末端位姿');const v=triple('ep-t'),q=endpoint.quaternion_xyzw,[x,y,z,w]=q,dot=x*v[0]+y*v[1]+z*v[2],cross=[y*v[2]-z*v[1],z*v[0]-x*v[2],x*v[1]-y*v[0]];return endpoint.flange_xyz_mm.map((p,i)=>p+2*dot*q[i]+(w*w-x*x-y*y-z*z)*v[i]+2*w*cross[i]);}
function poseCard(prefix,xyz,rpy){$(prefix).textContent=['X','Y','Z'].map((a,i)=>a+' '+xyz[i].toFixed(2)).join('\n');$(prefix+'-rpy').textContent='RPY ['+fixed(rpy,1)+']°';}
function showCurrent(){if(!plan&&!endpoint)return;try{if(plan){$('ep-start-label').textContent='规划起点 · base_link';poseCard('ep-start',plan.current.xyz_mm,plan.current.rpy_deg);}else{$('ep-start-label').textContent='当前起点 · base_link';poseCard('ep-start',toolCurrent(),endpoint.rpy_deg);}}catch(e){status(e.message,true);}}
function setMoveMode(value){const previous=$('ep-mode').value;try{moveValues[previous]=triple('ep-');}catch{}$('ep-mode').value=value;for(const b of document.querySelectorAll('[data-ep-mode]')){const selected=b.dataset.epMode===value;b.classList.toggle('selected',selected);b.setAttribute('aria-selected',String(selected));}
 if(!moveValues[value]){try{moveValues[value]=toolCurrent();}catch{moveValues[value]=[0,0,0];}}
 ['x','y','z'].forEach((a,i)=>$('ep-'+a).value=moveValues[value][i].toFixed(2));$('ep-xyz-label').textContent=value==='absolute'?'绝对目标 · base_link mm':'相对位移 · mm';$('ep-frame-wrap').classList.toggle('hidden',value==='absolute');window.invalidateEndpoint('移动方式已切换，请规划路径');
}
for(const b of document.querySelectorAll('[data-ep-mode]'))b.onclick=()=>setMoveMode(b.dataset.epMode);
$('ep-fill-current').onclick=()=>{try{const xyz=toolCurrent();setMoveMode('absolute');['x','y','z'].forEach((a,i)=>$('ep-'+a).value=xyz[i].toFixed(3));['roll','pitch','yaw'].forEach((a,i)=>$('ep-'+a).value=endpoint.rpy_deg[i].toFixed(3));window.invalidateEndpoint('已填入当前位姿，可修改目标后规划');}catch(e){failure(e);}};
$('ep-use-point').onclick=()=>{try{if(!point)throw Error('先点击头部图像选点');const offset=triple('ep-o');if(controlMode!=='endpoint')setControlMode('endpoint');setMoveMode('absolute');['x','y','z'].forEach((a,i)=>$('ep-'+a).value=(point.base_xyz_mm[i]+offset[i]).toFixed(3));window.invalidateEndpoint('已填入图像选点 + 基座偏移；尚未运动');log('感知选点已填入末端绝对目标',false,'perception',{xyz_mm:triple('ep-'),offset_mm:offset});}catch(e){failure(e);}};
function cross(canvas,space){if(!pixel||pixelSpace!==space)return;const g=canvas.getContext('2d'),[x,y]=pixel;g.strokeStyle='#ff5cc7';g.lineWidth=2;g.beginPath();g.moveTo(x-10,y);g.lineTo(x+10,y);g.moveTo(x,y-10);g.lineTo(x,y+10);g.stroke();}
function setFallback(value){if(fallback===value)return;fallback=value;for(const [key,canvasId]of [['head','sp-rgb'],['head_depth','sp-depth']]){const card=document.querySelector(`[data-camera="${key}"]`),img=card.querySelector('img');img.classList.toggle('hidden',!value);$(canvasId).classList.toggle('hidden',value);if(value)attachCamera(key,img);else{const entry=cameraStreams.get(key);if(entry){entry.stopped=true;clearTimeout(entry.timer);cameraStreams.delete(key);}img.removeAttribute('src');}}
 $('depth-view').disabled=$('depth-range').disabled=value;
 if(value){$('depth-kind').textContent='原始深度 · 0–3 m · 不可选点';$('depth-near').textContent='0 m';$('depth-far').textContent='3 m';}
}
for(const id of ['depth-view','depth-range'])$(id).onchange=()=>{viewRevision++;frame=null;pixel=null;frameTimes.length=0;};
async function draw(data,requestMs){
 const decoded=await Promise.all(['rgb','depth'].map(key=>new Promise((resolve,reject)=>{const img=new Image();img.onload=()=>resolve([key,img]);img.onerror=()=>reject(Error('头部图像解码失败'));img.src=data[key];})));
 setFallback(false);for(const [key,img]of decoded){const canvas=$('sp-'+key);canvas.width=key==='rgb'?data.width:(data.depth_width||data.width);canvas.height=key==='rgb'?data.height:(data.depth_height||data.height);canvas.getContext('2d').drawImage(img,0,0,canvas.width,canvas.height);cross(canvas,key==='rgb'?'color':data.depth_pixel_space||'color');canvas.closest('.camera').querySelector('.camera-placeholder').classList.add('hidden');}
 const isNew=frame?.image_stamp!==data.image_stamp;frame=data;lastImageAt=Date.now();const now=performance.now();if(isNew)frameTimes.push(now);while(frameTimes.length>1&&frameTimes[0]<now-2000)frameTimes.shift();const fps=frameTimes.length>1?((frameTimes.length-1)*1000/(now-frameTimes[0])).toFixed(1):'—';
 const native=data.depth_pixel_space==='depth',age=Math.round((data.image_age_ms||0)+requestMs);
 for(const key of ['head','head_depth']){const badge=document.querySelector(`[data-camera="${key}"] .camera-status`);badge.textContent='LIVE · '+fps+' fps';badge.classList.add('live');}
 $('depth-kind').textContent=native?`原生深度 · ${data.depth_width}×${data.depth_height}`:data.display_only_fill?'RGB 对齐 · 显示补孔':'RGB 对齐 · 原始空洞';
 const range=data.depth_range_m||[0,3];$('depth-near').textContent=range[0].toFixed(1)+' m';$('depth-far').textContent=range[1].toFixed(1)+' m';
 const alignment=data.aligned_depth_valid_fraction==null?'RGB 选点时按需配准':`对齐测量有效 ${(data.aligned_depth_valid_fraction*100).toFixed(0)}%`;
 $('depth-help').textContent=`原生有效 ${((data.raw_depth_valid_fraction??0)*100).toFixed(0)}% · ${alignment} · 补孔仅用于显示`;
 $('sp-status').textContent=(data.picking_ready?`同步 ${data.rgb_depth_skew_ms.toFixed(1)} ms`:'画面实时 · 选点等待停稳/反馈')+` · 帧龄 ≤${age} ms`;
 $('sp-status').title=(data.picking_error||'')+` 服务处理 ${data.processing_ms??'—'} ms；请求往返 ${requestMs.toFixed(0)} ms；帧龄为服务端采集年龄加完整往返的保守估计。`;
}
for(const name of ['rgb','depth'])$('sp-'+name).onclick=async e=>{
 try{if(!frame||fallback||Date.now()-lastImageAt>2000)throw Error('等待新鲜配准图像');const selected=frame,canvas=e.currentTarget,r=canvas.getBoundingClientRect(),ratio=Math.min(r.width/canvas.width,r.height/canvas.height),w=canvas.width*ratio,h=canvas.height*ratio;
 const x=(e.clientX-r.left-(r.width-w)/2)/ratio,y=(e.clientY-r.top-(r.height-h)/2)/ratio;if(x<0||y<0||x>=canvas.width||y>=canvas.height)return;
 pixel=[Math.floor(x),Math.floor(y)];pixelSpace=name==='depth'?(selected.depth_pixel_space||'color'):'color';point=null;window.updateSpatialControls();const result=await api('/api/perception/head/point','POST',{frame_id:selected.frame_id,u:pixel[0],v:pixel[1],space:pixelSpace});point=result;
 $('sp-point').textContent=`XYZ [${fixed(result.base_xyz_mm)}] mm · ${new Date(result.image_stamp*1000).toLocaleTimeString('zh-CN',{hour12:false})} · (${result.pixel.join(', ')})`;
 log('图像选点基座坐标',false,'perception',{xyz_mm:result.base_xyz_mm,pixel:result.pixel,image_stamp:result.image_stamp});window.updateSpatialControls();
 }catch(e){point=null;$('sp-point').textContent=e.message;toast(e.message,true);window.updateSpatialControls();}
};
function plotPath(p){
 const canvas=$('ep-path'),g=canvas.getContext('2d');g.clearRect(0,0,canvas.width,canvas.height);const path=p.tcp_path_mm;
 const views=[{name:'3D · 插值 FK 示意',project:v=>[(v[0]-v[1])*.707,(v[0]+v[1])*.408+v[2]*.816]}, {name:'XY · base_link mm',project:v=>[v[0],v[1]]},{name:'XZ · base_link mm',project:v=>[v[0],v[2]]}];
 views.forEach((view,index)=>{const x0=index*canvas.width/3+28,y0=42,w=canvas.width/3-50,h=canvas.height-90,pts=path.map(view.project),lo=[0,1].map(a=>Math.min(...pts.map(v=>v[a]))),hi=[0,1].map(a=>Math.max(...pts.map(v=>v[a]))),scale=Math.min(w/Math.max(hi[0]-lo[0],2),h/Math.max(hi[1]-lo[1],2))*.82;
 const xy=v=>{const z=view.project(v);return [x0+w/2+(z[0]-(lo[0]+hi[0])/2)*scale,y0+h/2-(z[1]-(lo[1]+hi[1])/2)*scale];};
 g.fillStyle='#647f91';g.font='13px sans-serif';g.fillText(view.name,x0,24);g.strokeStyle='#dae6ed';g.lineWidth=1;for(let i=0;i<=4;i++){g.beginPath();g.moveTo(x0,y0+i*h/4);g.lineTo(x0+w,y0+i*h/4);g.stroke();g.beginPath();g.moveTo(x0+i*w/4,y0);g.lineTo(x0+i*w/4,y0+h);g.stroke();}
 g.beginPath();path.forEach((v,i)=>{const [x,y]=xy(v);i?g.lineTo(x,y):g.moveTo(x,y);});g.strokeStyle='#427faf';g.lineWidth=3;g.stroke();
 for(const segment of p.segments){const [x,y]=xy(segment.target.xyz_mm);g.fillStyle='#427faf';g.beginPath();g.arc(x,y,3,0,7);g.fill();g.font='10px sans-serif';g.fillText(String(segment.index),x+5,y-6);}
 for(const [v,color,label]of [[path[0],'#20a17a','S'],[path.at(-1),'#e3a144','E']]){const [x,y]=xy(v);g.fillStyle=color;g.strokeStyle='white';g.lineWidth=2;g.beginPath();g.arc(x,y,6,0,7);g.fill();g.stroke();g.fillStyle=color;g.font='bold 12px sans-serif';g.fillText(label,x+8,y+12);}
 g.fillStyle='#7a929f';g.font='10px sans-serif';g.fillText(index?`X ${Math.min(...path.map(v=>v[0])).toFixed(1)} → ${Math.max(...path.map(v=>v[0])).toFixed(1)}`:'起点 S → 终点 E · 数字为分段终点',x0,canvas.height-15);
 });
}
function renderSegments(p){const holder=$('ep-segments');holder.replaceChildren();for(const s of p.segments){const row=document.createElement('div');row.className='segment-row';row.dataset.segment=s.index;const index=document.createElement('strong');index.textContent=String(s.index).padStart(2,'0');const middle=document.createElement('div');middle.textContent='XYZ ['+fixed(s.target.xyz_mm,1)+']';const q=document.createElement('small');q.textContent='目标关节 ['+fixed(s.target_deg,2)+']°';const delta=document.createElement('small');delta.textContent='Δ关节 ['+fixed(s.joint_delta_deg,2)+']°';middle.append(q,delta);const dist=document.createElement('span');dist.textContent=s.distance_mm.toFixed(1)+' mm';row.append(index,middle,dist);holder.append(row);}}
window.renderEndpointProgress=motion=>{if(!motion||!state?.control?.busy||motion.phase!=='running')return;status(`末端分段执行：第 ${motion.current_segment} / ${motion.segment_count} 段 · 实际到位 ${motion.completed_segments} 段`);for(const row of $('ep-segments').children){const i=Number(row.dataset.segment);row.classList.toggle('verified',i<=motion.completed_segments);row.classList.toggle('active',i===motion.current_segment&&i>motion.completed_segments);}};
$('ep-preview').onclick=async()=>{
 window.invalidateEndpoint();planning=true;window.updateSpatialControls();const epoch=generation;status('正在计算各段 IK、FK 回代和完整路径…');
 try{const request={part:$('ep-part').value,mode:$('ep-mode').value,xyz_mm:triple('ep-'),relative_frame:$('ep-frame').value,tcp_offset_mm:triple('ep-t'),rpy_deg:$('ep-orientation').checked?['roll','pitch','yaw'].map(a=>number('ep-'+a)):null};const result=await api('/api/endpoint/preview','POST',request);if(epoch!==generation){status('规划期间目标已变化，请重新规划',true);return;}plan=result;plannedAt=Date.now();showCurrent();poseCard('ep-target',plan.target.xyz_mm,plan.target.rpy_deg);
 $('ep-plan-summary').textContent=`${plan.segment_count} 段 · 总位移 ${plan.distance_mm.toFixed(2)} mm · 每段 ≤${plan.max_segment_distance_mm} mm / 每关节 ≤${plan.max_segment_joint_deg}° · IK 回代 ${plan.ik_position_error_mm.toFixed(3)} mm / ${plan.ik_rotation_error_deg.toFixed(3)}°`;
 plotPath(plan);renderSegments(plan);$('ep-segments').classList.remove('path-stale');status('路径已生成；检查起终点与现场空间，勾选确认后执行。');
 }catch(e){failure(e);}finally{planning=false;window.updateSpatialControls();}
};
$('ep-execute').onclick=async()=>{
 try{if(!plan||!$('ep-confirm').checked||!sameStart())throw Error('先规划路径并检查起点与确认项');const speed=number('ep-speed');if(speed<.1||speed>2)throw Error('速度应为 0.1～2%');const selected=plan;
  const job=await command('endpoint',{plan_id:selected.id,confirmed:true,speed_scale:speed/100},`${partLabels[selected.part]}末端路径`,selected.execution_timeout_seconds*1000),report=job.result;
  if(report?.endpoint_verified){status(`全部 ${report.completed_segments} / ${report.segment_count} 段实际到位：${report.position_error_mm.toFixed(3)} mm / ${report.rotation_error_deg.toFixed(3)}°`);for(const row of $('ep-segments').children)row.classList.add('verified');}
  plan=null;$('ep-confirm').checked=false;lastRead=0;
 }catch(e){plan=null;failure(e);const data=await api('/api/endpoint/last-report').catch(()=>null);if(data?.report?.phase==='failed')for(const row of $('ep-segments').children)if(Number(row.dataset.segment)===data.report.current_segment)row.classList.add('failed');}
 finally{window.updateSpatialControls();}
};
async function loop(){
 const began=performance.now();
 if(config&&connected&&!document.hidden){
  $('sp-tool-info').textContent=config.tool_reference||'默认控制 URDF 法兰原点';
  try{if(!config.perception_available)throw Error(config.perception_error||'头部配准未就绪');const revision=viewRevision,t=performance.now(),query=new URLSearchParams({depth_view:$('depth-view').value,depth_range:$('depth-range').value,include_references:'false'});const data=await api('/api/perception/head/frame?'+query);if(revision===viewRevision)await draw(data,performance.now()-t);lastSensorError='';}
  catch(e){if(Date.now()-lastImageAt>2000){frame=null;point=null;setFallback(true);$('sp-status').textContent='原始图像 · 坐标选点未就绪';$('sp-status').title=e.message;for(const key of ['head','head_depth']){const data=state?.cameras?.[key],badge=document.querySelector(`[data-camera="${key}"] .camera-status`);badge.textContent=data?.available?'LIVE · 原始流':'等待图像';badge.classList.toggle('live',!!data?.available);const card=badge.closest('.camera');if(!data?.available){card.querySelector('.camera-placeholder').classList.remove('hidden');card.querySelector('img').style.opacity='.3';}else if(card.querySelector('img').classList.contains('loaded')){card.querySelector('.camera-placeholder').classList.add('hidden');card.querySelector('img').style.opacity='1';}}}if(e.message!==lastSensorError||Date.now()-lastSensorLog>15000){lastSensorError=e.message;lastSensorLog=Date.now();log('头部 RGB-D：'+e.message,true,'perception');}}
  window.updateSpatialControls();
 }
 setTimeout(loop,Math.max(20,125-(performance.now()-began)));
}
async function readEndpoint(){
 if(config?.endpoint_available&&connected&&!document.hidden&&!planning&&!state?.control?.busy&&!reading&&Date.now()-lastRead>1500){reading=true;const part=$('ep-part').value;try{const data=await api('/api/endpoint/state?part='+part);if(part===$('ep-part').value){endpoint=data;lastRead=Date.now();showCurrent();}}catch(e){if(controlMode==='endpoint')status(e.message,true);lastRead=Date.now();}finally{reading=false;}}
 setTimeout(readEndpoint,300);
}
readEndpoint();
loop();
})();
