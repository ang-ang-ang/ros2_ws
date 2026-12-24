"use strict";
let adaptiveLastLive=null;
window.updateAdaptiveLive=data=>{if(data?.quality?.corners)adaptiveLastLive={corners:data.quality.corners,camera:camera(),received:performance.now()};};
function adaptiveMetric(label,value){const div=document.createElement('div');const small=document.createElement('small'),strong=document.createElement('strong');small.textContent=label;strong.textContent=value;div.append(small,strong);$('adaptive-metrics').append(div);}
window.renderAdaptiveCoverage=(plan,run)=>{
 if($('auto-strategy').value!=='adaptive')return;
 const memory=run?.adaptive||active?.adaptive_collection;
 const a=plan?.trajectory?.adaptive||memory,n=a?.grid_size||Number($('auto-grid').value);
 const coverage=memory?.coverage;const info=active?.solve_camera_info||status?.cameras?.[camera()]||{width:640,height:480};
 const canvas=$('adaptive-grid');canvas.height=Math.round(canvas.width*(info.height||480)/(info.width||640));
 const g=canvas.getContext('2d'),w=canvas.width,h=canvas.height;g.clearRect(0,0,w,h);g.fillStyle='#eff5f7';g.fillRect(0,0,w,h);
 const train=coverage?.groups?.train,validation=coverage?.groups?.validation;
 for(let r=0;r<n;r++)for(let c=0;c<n;c++){
  const index=r*n+c,x=c*w/n,y=r*h/n,t=train?.sample_hits[index]||0,v=validation?.sample_hits[index]||0;
  g.fillStyle=t?'#17839838':v?'#df99503a':'#f1f5f7';g.fillRect(x,y,w/n,h/n);g.strokeStyle='#94adba';g.strokeRect(x,y,w/n,h/n);
  g.fillStyle='#294e60';g.font='13px sans-serif';g.fillText(`${index+1} · T${t} / V${v}`,x+8,y+20);
 }
 for(const view of memory?.observations||[]){g.fillStyle=view.role==='validation'?'#dc913c':'#087c91';g.beginPath();g.arc(view.center[0]*w,view.center[1]*h,4,0,Math.PI*2);g.fill();}
 if(adaptiveLastLive?.camera===camera()&&performance.now()-adaptiveLastLive.received<2000){g.fillStyle='#00aa64';for(const [x,y]of adaptiveLastLive.corners)g.fillRect(x/(info.width||640)*w-1.5,y/(info.height||480)*h-1.5,3,3);}
 $('adaptive-grid-title').textContent=`角点覆盖 · ${n}×${n}（绿点为实时角点）`;
 $('adaptive-metrics').replaceChildren();
 adaptiveMetric('实际角点覆盖',`${coverage?.covered_cells||0} / ${n*n}`);
 adaptiveMetric('训练角点凸包覆盖',((coverage?.training_hull_fraction||0)*100).toFixed(1)+'%');
 adaptiveMetric('训练中心位置覆盖',`${train?.center_hits?.filter(x=>x>0).length||0} / ${n*n}`);
 adaptiveMetric('已保存训练 / 独立验证',`${train?.samples||0} / ${validation?.samples||0}`);
 const predicted=coverage?.predicted_reachable_cells||a?.predicted_reachable_cells;adaptiveMetric('候选预测覆盖',predicted?`${predicted.length} / ${n*n}`:'学习图像响应后更新');
 const errors=memory?.prediction_error_px;adaptiveMetric('最近图像预测 RMS',errors?.length?errors.at(-1).toFixed(2)+' px':'—');
 $('adaptive-envelope').textContent=a?`模型：${a.model_kind}\n`+a.lower_deg.map((v,i)=>`J${i+1}: [${v.toFixed(2)}, ${a.upper_deg[i].toFixed(2)}]°`).join('\n')+`\n单步 ≤${a.max_step_deg}°，速度 ≤${(a.max_speed_scale*100).toFixed(1)}%`:'生成预览后显示每轴允许范围。';
 const missing=coverage?.missing_cells?.map(i=>i+1)||[];
 $('adaptive-note').textContent=memory?.warning||
  (coverage?`实际尚未覆盖格子：${missing.length?missing.join('、'):'无'}。${train?.area_ratio?'训练面积比 '+train.area_ratio.toFixed(2)+'，距离跨度 '+train.depth_span_mm.toFixed(1)+' mm。':''}`:
   `${a?.unreachable_cells?.length?'候选暂未覆盖格子：'+a.unreachable_cells.map(i=>i+1).join('、')+'。':''}角点覆盖、中心分布、倾角和距离分别记忆。候选网格预测是有限搜索的估计；视野、板大小及关节范围可能使部分格子无法覆盖，不会为追格子突破限位。`);
};
for(const button of document.querySelectorAll('[data-auto-speed]'))button.onclick=()=>{$('auto-speed').value=button.dataset.autoSpeed;invalidateAutoPlan();};
window.addEventListener('resize',()=>window.renderAdaptiveCoverage(autoPlan,autoRun?.run&&active&&autoRun.run.session_id===active.id?autoRun.run:null));
