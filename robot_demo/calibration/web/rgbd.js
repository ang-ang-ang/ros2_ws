"use strict";
const rgbdHint=document.createElement('p');rgbdHint.id='rgbd-live';rgbdHint.className='hint';
$('capture-hint').after(rgbdHint);
window.updateRGBD=()=>{
  const enabled=mode()!=='depth'&&(active?!!active.config.record_depth:$('record-depth').checked);
  $('rgbd-fields').classList.toggle('hidden',mode()==='depth');
  if(mode()==='depth'){rgbdHint.className='hint';rgbdHint.textContent='当前为独立深度验证会话，采集原始深度与距离记录。';return;}
  if(active)return;
  const depth=status?.cameras?.[camera()]?.depth;
  rgbdHint.className='hint';
  rgbdHint.textContent=enabled?(depth?.available?`将保存 RGB + ${depth.encoding} 深度（${depth.width}×${depth.height}）；配对上限 ${$('rgbd-skew').value} ms。`:'等待深度流；缺帧时拒绝采集，整组不会部分保存。'):'本会话采集单路图像。';
};
window.renderRGBDLive=data=>{
  if(!active?.config.record_depth){rgbdHint.className='hint';rgbdHint.textContent='此会话未启用配对深度；历史样本不能补回采集时的深度。';return;}
  if(!data){rgbdHint.className='hint';rgbdHint.textContent='等待 RGB—深度配对检查…';return;}
  rgbdHint.className=data.ready?'hint':'error';
  rgbdHint.textContent=data.ready?`RGB—深度 ${data.pairing.skew_ms.toFixed(1)} / ${data.pairing.max_skew_ms} ms · 可保存原始深度。${data.warnings.join('；')}`:data.error;
};
window.renderRGBDSummary=s=>{
  const summary=s?.rgbd_summary;
  $('rgbd-summary').textContent=summary?`配对深度 ${summary.paired} / ${summary.total} 组 · 尺度与内部外参齐备 ${summary.cross_validation_ready} 组${summary.max_skew_ms!==null?' · 最大时间差 '+summary.max_skew_ms.toFixed(1)+' ms':''}。历史无深度样本保留原状。`:'';
};
window.rgbdCell=s=>{
  const td=cell('');const pair=s.rgbd;
  if(!pair){td.textContent='未采集';return td;}
  const depth=pair.depth;
  td.append(document.createTextNode(`${depth.encoding} · ${pair.pairing.skew_ms.toFixed(1)} ms`));
  const detail=document.createElement('small');detail.textContent=`${depth.width}×${depth.height} · 有效 ${(depth.valid_fraction*100).toFixed(1)}%`;
  td.append(detail);
  if(pair.warnings.length){const warning=document.createElement('small');warning.className='error';warning.textContent=pair.warnings.join('；');td.append(warning);}
  return td;
};
window.openSampleDepth=s=>{
  const pair=s.rgbd;$('sample-depth').classList.toggle('hidden',!pair);
  $('sample-depth-image').removeAttribute('src');
  if(!pair)return;
  const root=`/api/sessions/${active.id}/samples/${s.id}/depth`;
  $('sample-depth-image').src=root+'/preview.png';
  $('sample-depth-download').href=root+'/raw';
  $('sample-depth-json').textContent=JSON.stringify(pair,null,2);
  const d=pair.depth;
  $('sample-depth-info').textContent=`${d.width}×${d.height} · ${d.encoding} · Δt ${pair.pairing.skew_ms.toFixed(2)} ms · ${d.scale_m_per_unit===null?'尺度未知':d.scale_m_per_unit+' m/单位'} · ${d.frame_id}。图中黑色为无效深度。RGB 与深度是独立光学坐标，预览未对齐。${pair.warnings.join('；')}`;
};
for(const id of ['record-depth','rgbd-skew'])$(id).addEventListener('change',()=>window.updateRGBD());
window.updateRGBD();
