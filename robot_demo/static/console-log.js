"use strict";
(()=>{
const entries=[],rank={DEBUG:10,INFO:20,WARN:30,ERROR:40};let cursor=0,stream=null,running=false,lastFailure=0;
const el=id=>document.getElementById(id);
function append(item){entries.push(item);entries.sort((a,b)=>a.timestamp-b.timestamp);if(entries.length>500)entries.shift();render();}
function render(){
 const list=el('event-log'),atEnd=list.scrollHeight-list.scrollTop-list.clientHeight<45,minimum=rank[el('log-level').value];list.replaceChildren();
 for(const event of entries.filter(x=>rank[x.level]>=minimum)){
  const row=document.createElement('li');row.className=event.level;
  const time=document.createElement('time');time.textContent=new Date(event.timestamp*1000).toLocaleTimeString('zh-CN',{hour12:false})+'.'+String(Math.floor(event.timestamp%1*1000)).padStart(3,'0');
  const level=document.createElement('span');level.className='log-level';level.textContent=event.level;
  const component=document.createElement('span');component.className='log-component';component.textContent=event.component;
  const text=document.createElement('div');text.className='log-message';text.textContent=event.message;
  const d=event.details||{},brief=[d.kind,({l:'左臂',r:'右臂',b:'腰部',h:'头部'})[d.part]||d.part,d.axis!=null?'J'+d.axis:null,d.delta!=null?'Δ'+d.delta+'°':null,d.opening!=null?'开口 '+d.opening+'%':null,d.height!=null?'升高 '+d.height+' cm':null,d.segments!=null?'共 '+d.segments+' 段':null,d.index!=null?'段 '+d.index:null,d.error,d.reason,d.duration_ms!=null?d.duration_ms+' ms':null,d.job_id?'任务 '+d.job_id.slice(0,8):null].filter(x=>x!=null).join(' · ');
  if(brief){const small=document.createElement('small');small.textContent=brief;text.append(small);}
  if(Object.keys(d).length){const details=document.createElement('details'),summary=document.createElement('summary'),pre=document.createElement('pre');summary.textContent='详情';pre.textContent=JSON.stringify(d,null,2);details.append(summary,pre);text.append(details);}
  row.append(time,level,component,text);list.append(row);
 }
 el('event-count').textContent=entries.length+' 条';if(atEnd)list.scrollTop=list.scrollHeight;
 const last=entries.at(-1);el('log-summary').textContent=last?last.message:'控制、IK 与故障事件';
}
window.OpsLog={
 add(message,error=false,component='web',details={}){append({timestamp:Date.now()/1000,level:error?'ERROR':'INFO',component,message,details});},
 start(){if(running)return;running=true;poll();},
 entries:()=>structuredClone(entries)
};
async function poll(){
 try{if(typeof api==='function'&&connected&&!document.hidden){const response=await api('/api/logs?after='+cursor+'&limit=200');
  if(stream&&stream!==response.stream_id){cursor=0;window.OpsLog.add('控制服务已重启，重新读取运行日志',false,'system');}
  else{if(response.truncated)append({timestamp:Date.now()/1000,level:'WARN',component:'system',message:'部分较早日志已被服务端环形缓冲淘汰',details:{}});for(const item of response.items)append(item);cursor=response.cursor;}
  stream=response.stream_id;
 }}catch(e){if(Date.now()-lastFailure>15000){lastFailure=Date.now();append({timestamp:Date.now()/1000,level:'WARN',component:'network',message:'日志读取失败：'+e.message,details:{}});}}
 if(running)setTimeout(poll,1000);
}
el('log-level').onchange=render;
el('log-clear').onclick=()=>{entries.length=0;render();};
el('log-toggle').onclick=()=>{const collapsed=document.body.classList.toggle('logs-collapsed');el('log-toggle').textContent=collapsed?'展开':'收起';el('log-toggle').setAttribute('aria-expanded',String(!collapsed));window.dispatchEvent(new Event('resize'));};
el('log-export').onclick=()=>{const blob=new Blob([JSON.stringify({schema_version:1,exported_at:new Date().toISOString(),events:entries},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),link=document.createElement('a');link.href=url;link.download='inex_runtime_'+Date.now()+'.json';link.click();setTimeout(()=>URL.revokeObjectURL(url),1000);};
})();
