"use strict";
(()=>{
let latest=null,liveAt=0,lastIdentity='',liveError='';
const readyFresh=()=>!!latest&&!!active&&latest.session_id===active.id&&latest.revision===active.revision&&Date.now()-liveAt<2500;
function metric(holder,label,value){const box=document.createElement('div'),small=document.createElement('small'),strong=document.createElement('strong');small.textContent=label;strong.textContent=value;box.append(small,strong);holder.append(box);}
function noteList(holder,notes){holder.replaceChildren();for(const text of notes){const li=document.createElement('li');li.textContent=text;holder.append(li);}}
const number=(v,d=1)=>Number.isFinite(v)?v.toFixed(d):'—';
window.invalidateCollectionLive=()=>{latest=null;liveAt=0;liveError='';};
window.updateCollectionControls=()=>{
 if(mode()!=='handeye')return;
 const fresh=readyFresh(),a=active?.assessment;
 $('capture').disabled=$('capture').disabled||!fresh||!latest.capture_ready;
 document.querySelector('[data-action="handeye"]').disabled=document.querySelector('[data-action="handeye"]').disabled||!a?.ready_to_solve;
 for(const id of ['guide-refresh','guide-export'])$(id).disabled=!connected||!active||locked||solving||!!window.calibrationAutoBusy;
 if(!fresh&&active){$('guide-live').textContent=liveError||'等待当前会话的新鲜预览；保存前需完整角点、时间匹配、停稳和不同姿态。';$('guide-live').className='guide-live waiting';}
};
window.updateCollectionLive=data=>{
 if(!data.guidance||data.guidance.session_id!==active?.id||data.guidance.revision!==active?.revision)return;
 latest=data.guidance;liveAt=Date.now();liveError='';const g=latest;
 $('guide-live').textContent=g.capture_ready?'可以采集：完整角点、停稳/同步与姿态差异检查通过；仍需人工确认紫色原点一致。':g.blockers.join('；');
 $('guide-live').className='guide-live '+(g.capture_ready?'ready':'waiting');
 if(g.view){const v=g.view;$('guide-current').textContent=`当前：${v.corner_count}/${v.expected_corner_count} 内角点 · 倾角 ${number(v.tilt_deg)}° · 横/纵法向 [${number(v.normal_x_deg)}, ${number(v.normal_y_deg)}]° · 光轴 Z ${number(v.center_depth_mm)} mm · 重投影 ${number(v.reprojection_rms_px,3)} px`+(g.warnings.length?' · '+g.warnings.join('；'):'');}
 else $('guide-current').textContent='当前帧没有完整可靠的棋盘姿态；无法评估当前视角。';
 updateControls();drawCoverage();
};
window.collectionLiveError=text=>{latest=null;liveAt=0;liveError='当前帧不可采集：'+text;$('guide-live').textContent=liveError;$('guide-live').className='guide-live waiting';updateControls();};
window.updateCollectionGuide=()=>{
 const show=mode()==='handeye';$('collection-guide').classList.toggle('hidden',!show);if(!show)return;
 const identity=(active?.id||'new')+':'+camera();if(identity!==lastIdentity){latest=null;liveAt=0;liveError='';lastIdentity=identity;$('guide-current').textContent='等待当前视角';$('guide-live').textContent='建立外参会话后检查完整角点、时间匹配、停稳和新姿态。';$('guide-live').className='guide-live waiting';}
 $('guide-camera').textContent=`${labels[camera()]} · 安装参考 ${active?.mount_frame||({head:'Head_link',wrist_a:'右法兰',wrist_b:'左法兰'})[camera()]} · 采集使用实际关节和完整 FK，包含腰部姿态。`;
 const a=active?.assessment,holder=$('guide-metrics');holder.replaceChildren();
 if(!a?.applicable){$('guide-state').textContent='先建立外参会话';$('guide-state').className='badge';noteList($('guide-next'),['核对相机、对应法兰和棋盘规格；棋盘与底盘固定后建立外参会话。']);drawCoverage();return;}
 const t=a.targets;metric(holder,'训练样本 · 最低 / 建议',`${a.counts.train} / ${t.minimum_train} · 建议 ${t.recommended_train}`);metric(holder,'独立验证 · 最低 / 建议',`${a.counts.validation} / ${t.minimum_validation} · 建议 ${t.recommended_validation}`);
 metric(holder,'安装参考旋转跨度 · 要求 ≥20°',number(a.motion.rotation_span_deg)+'°');metric(holder,'第二旋转方向 · 要求 ≥4°',number(a.motion.rotation_singular_values_deg[1])+'°');
 metric(holder,'横 / 纵视角跨度',`${number(a.views.normal_x_span_deg)}° / ${number(a.views.normal_y_span_deg)}°`);metric(holder,'棋盘光轴距离范围',`${number(a.views.depth_min_mm)} → ${number(a.views.depth_max_mm)} mm`);
 $('guide-state').textContent=a.ready_to_solve?'数据预检通过 · 可求解':'需补采 / 检查';$('guide-state').className='badge '+(a.ready_to_solve?'ok':'bad');
 noteList($('guide-next'),[...a.blockers,...a.recommendations,...a.warnings.slice(0,3)]);
 drawCoverage();
};
function drawCoverage(){
 const a=active?.assessment,info=active?.solve_camera_info;
 const image=$('guide-image'),g=image.getContext('2d');g.clearRect(0,0,image.width,image.height);g.fillStyle='#f1f6f8';g.fillRect(0,0,image.width,image.height);
 if(info){
  for(const s of active.samples){if(s.role==='excluded'||!s.corners)continue;g.fillStyle=s.role==='train'?'#13889a50':'#de984e80';for(const [x,y]of s.corners)g.fillRect(x/info.width*image.width-1,y/info.height*image.height-1,2,2);}
  for(let row=0;row<3;row++)for(let col=0;col<3;col++){const i=row*3+col,x=col*image.width/3,y=row*image.height/3;g.strokeStyle='#99b9c6';g.strokeRect(x,y,image.width/3,image.height/3);g.fillStyle='#123b4b';g.font='12px sans-serif';g.fillText(`T ${a?.coverage?.train.sample_hits[i]||0} / V ${a?.coverage?.validation.sample_hits[i]||0}`,x+8,y+18);}
 }
 const angles=$('guide-angles'),ctx=angles.getContext('2d'),pad=32,w=angles.width,h=angles.height;ctx.clearRect(0,0,w,h);ctx.fillStyle='#f1f6f8';ctx.fillRect(0,0,w,h);
 const xy=v=>[pad+(v.normal_x_deg+90)/180*(w-pad*2),h-pad-(v.normal_y_deg+90)/180*(h-pad*2)];
 ctx.strokeStyle='#b7cbd3';ctx.strokeRect(pad,pad,w-2*pad,h-2*pad);ctx.beginPath();ctx.moveTo(w/2,pad);ctx.lineTo(w/2,h-pad);ctx.moveTo(pad,h/2);ctx.lineTo(w-pad,h/2);ctx.stroke();ctx.fillStyle='#476c7c';ctx.font='12px sans-serif';ctx.fillText('横倾角 -90° → +90°',pad,h-8);ctx.fillText('纵倾角 ±90°',pad,18);
 for(const v of a?.per_view||[]){if(v.normal_x_deg===undefined)continue;const [x,y]=xy(v);ctx.fillStyle=v.role==='train'?'#13889a':'#de984e';ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.fill();}
 if(readyFresh()&&latest.view){const [x,y]=xy(latest.view);ctx.strokeStyle='#098456';ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,7,0,Math.PI*2);ctx.stroke();}
}
$('guide-refresh').onclick=()=>guard(async()=>{renderSession(await api('/api/sessions/'+active.id));message('已按当前样本重新评估；原图、分组和数据未修改。');});
$('guide-export').onclick=()=>guard(async()=>{const s=await api('/api/sessions/'+active.id);const payload={session_id:s.id,revision:s.revision,backend:s.backend,camera:s.config.camera,serial:s.serial,mount_frame:s.mount_frame,data_quality:s.assessment,result_revision:s.result?.revision??null,result_status:s.result?.status??null,result_created:s.result?.created??null,result_stale:!!s.result?.stale,extrinsic_quality:s.result?.quality_evaluation||null,hardware_motion_requested:false};const blob=new Blob([JSON.stringify(payload,null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),link=document.createElement('a');link.href=url;link.download=`handeye_quality_${s.id}_r${s.revision}.json`;link.click();setTimeout(()=>URL.revokeObjectURL(url),1000);});
window.renderHandeyeQuality=r=>{
 const panel=$('handeye-quality');panel.classList.toggle('hidden',r?.kind!=='handeye');if(r?.kind!=='handeye')return;
 const q=r.quality_evaluation,holder=$('handeye-quality-metrics');holder.replaceChildren();
 if(!q){noteList($('handeye-quality-notes'),['历史结果没有扩展质量评估；可用已有样本重新求解（不运动）。']);return;}
 metric(holder,'独立验证预测棋盘 · 最大',number(q.pixel_prediction.validation.max_px,3)+' px');
 metric(holder,'算法差异 · 最大平移 / 旋转',`${number(q.method_consensus.max_translation_mm,3)} mm / ${number(q.method_consensus.max_rotation_deg,3)}°`);
 const b=q.training_subset_stability;metric(holder,'训练子集稳定性 · 最大差异',`${number(b.max_translation_mm,3)} mm / ${number(b.max_rotation_deg,3)}°`);metric(holder,'训练子集求解成功',`${b.successful} / ${b.attempted}`);
 const notes=[...(r.stale?['样本已变更，当前结果过期；请重新求解。']:[]),...q.warnings];
 if(r.data_quality?.invalid_sample_ids.length)notes.push('需检查样本：'+r.data_quality.invalid_sample_ids.map(x=>x.slice(0,8)).join('、'));
 if(r.validation)for(const v of r.validation.per_view)if(v.position_mm>5||v.rotation_deg>1)notes.push(`验证图 ${v.id.slice(0,8)}：${number(v.position_mm,3)} mm / ${number(v.rotation_deg,3)}°；检查原点、板移动、时间匹配和 FK。`);
 noteList($('handeye-quality-notes'),notes.length?notes:['扩展检查未发现异常。训练子集结果是稳定性检查，不是统计置信区间或绝对精度认证。']);
};
document.addEventListener('keydown',event=>{if(event.code==='Space'&&!event.repeat&&event.target===document.body&&active&&mode()==='handeye'&&!$('capture').disabled){event.preventDefault();$('capture').click();}});
setInterval(()=>{if(mode()==='handeye'&&active&&!readyFresh()){updateControls();if(latest){latest=null;drawCoverage();}}},500);
updateCollectionGuide();renderHandeyeQuality(active?.result);
})();
