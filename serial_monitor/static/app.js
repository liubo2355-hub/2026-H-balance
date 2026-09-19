'use strict';
// Use fixed session-time bins and retain their first available point. Never
// choose points by their error, interpolate values, or mutate the source rows.
function sampleByInterval(data, intervalMs, timeOf) {
 if(![0,200,500,1000].includes(intervalMs))throw new Error('不支持的采样间隔');
 if(intervalMs===0)return data;
 let lastBin=null;
 return data.filter(row=>{const t=timeOf(row);if(!Number.isFinite(t))throw new Error('记录时间无效');const bin=Math.floor((t*1000+1e-6)/intervalMs);if(bin===lastBin)return false;lastBin=bin;return true;});
}
function sampleCsv(text, intervalMs) {
 if(intervalMs===0)return text;
 // Our server exports ISO timestamps and numeric fields: none contain commas
 // or embedded newlines. Preserve the original values and empty legacy fields.
 const lines=text.replace(/^\uFEFF/,'').trimEnd().split(/\r?\n/),header=lines.shift();
 const timeIndex=header.split(',').indexOf('plot_time_s');
 if(timeIndex<0)throw new Error('CSV 缺少记录时间');
 const selected=sampleByInterval(lines.filter(line=>line.length),intervalMs,line=>{const value=line.split(',')[timeIndex];return value?.trim()?Number(value):NaN;});
 return [header+',export_interval_ms',...selected.map(line=>line+','+intervalMs)].join('\r\n')+'\r\n';
}
const $ = id => document.getElementById(id);
let rows=[], fields=[], session=null, since=0, status=null, paused=false, frozen=[], busy=false, pollBusy=false, hover=null, plotRows=[];
const fmt=(v,n=2)=>v===null||v===undefined?'—':Number(v).toFixed(n);
const pct=v=>v===null||v===undefined?'—':(v*100).toFixed(2)+'%';
const modeName=v=>({0:'空闲',1:'普通平衡',2:'TASK 1',3:'归零',4:'TASK 2',5:'TASK 3'}[v]||`模式 ${v}`);
function message(text,error=false){$('notice').textContent=text;$('notice').classList.toggle('error',error);}
async function request(path,body){
 const options=body===undefined?{}:{method:'POST',headers:{'Content-Type':body instanceof ArrayBuffer?'application/octet-stream':'application/json'},body:body instanceof ArrayBuffer?body:JSON.stringify(body)};
 const response=await fetch(path,options);const data=await response.json();if(!response.ok)throw new Error(data.error||'请求失败');return data;
}
async function ports(){try{const old=$('port').value;const data=await request('/api/ports');$('port').replaceChildren();for(const p of data.ports){const o=document.createElement('option');o.value=p.device;o.textContent=`${p.device} · ${p.description}`;$('port').append(o);}if(!data.ports.length){const o=document.createElement('option');o.value='';o.textContent='未检测到 COM 串口';$('port').append(o);}if([...$('port').options].some(o=>o.value===old))$('port').value=old;}catch(e){message(e.message,true);}}
function setBusy(value){busy=value;for(const id of ['connect','disconnect','demo','import','refresh'])$(id).disabled=value;updateButtons();}
function updateButtons(){const running=status&&['connected','demo'].includes(status.state);$('connect').disabled=busy||running;$('disconnect').disabled=busy||!running;$('port').disabled=busy||running;$('baud').disabled=busy||running;for(const id of ['csv','png'])$(id).disabled=busy||!rows.length;$('raw').disabled=busy||!(rows.length||status?.diagnostic?.count);$('diagnostic').disabled=busy||!status?.diagnostic?.count;}
async function action(path,body={}){
 if(busy)return;
 const replaces=['/api/connect','/api/import','/api/demo'].includes(path);
 if(replaces&&status&&['connected','demo'].includes(status.state)&&!confirm('这会停止当前采集并开启新会话。已有记录会保留，是否继续？'))return;
 setBusy(true);
 try{const data=await request(path,body);if(replaces){resetView(data.session?.id);status=data;}else status=data;updateStatus();message(path==='/api/disconnect'?'采集已停止，记录已保存，可以导出。':path==='/api/import'?'历史数据导入完成，正在加载曲线。':path==='/api/demo'?'演示模式：这是合成数据，不代表硬件实测。':'串口已连接，等待数据；请确认下位机波特率和日志输出。');}
 catch(e){message(e.message,true);}finally{setBusy(false);await poll();}
}
function resetView(id){session=id;since=0;rows=[];frozen=[];paused=false;hover=null;$('pause').textContent='暂停画面';}
async function poll(){
 if(pollBusy||busy)return;pollBusy=true;
 try{
  let data=await request(`/api/frames?since=${since}`);
  if(busy)return;
  if((data.session?.id||null)!==session){resetView(data.session?.id||null);data=await request('/api/frames?since=0');}
  status=data;
  for(const row of data.rows){if(row.seq>since){rows.push(row);since=row.seq;}}
  if(rows.length>20000)rows.splice(0,rows.length-20000);
  updateStatus();drawAll();
 }catch(e){$('badge').textContent='服务未连接';$('badge').className='badge error';$('signal').textContent='● 本地服务不可用';message('无法连接本地服务。请重新运行“启动监测.cmd”，采集记录仍保存在 recordings 文件夹。',true);}
 finally{pollBusy=false;}
}
function updateStatus(){
 if(!status)return;
 const s=status,v=s.latest?.v,st=s.stats||{},running=['connected','demo'].includes(s.state);
 const diag=s.diagnostic||{},dv=diag.latest;
 $('diag-count').textContent=`${(diag.count||0).toLocaleString()} / ${fmt(diag.rate_hz,1)} Hz`;
 $('diag-missing').textContent=`${diag.missing||0} / ${dv?.firmware_dropped||0}`;
 $('diag-latest').textContent=dv?`球速 K230 / 控制器：${fmt(dv.ball_vel,1)} / ${fmt(dv.profile_velocity,1)} mm/s；指令限速前 / 后：${fmt(dv.pid_raw)} / ${fmt(dv.pid_out)}°。${dv.value_clipped?'本帧存在超出诊断编码范围的值。':''}`:'等待诊断版固件。普通波形与误差统计继续使用原通道。';
 const labels={idle:'未连接',connected:'串口已连接',demo:'演示模式',imported:'历史日志',stopped:'采集已停止',error:'连接中断'};
 $('badge').textContent=labels[s.state]||s.state;$('badge').className='badge '+s.state;
 $('source').textContent=s.session?.label||'—';$('duration').textContent=`${Math.floor(s.duration/60).toString().padStart(2,'0')}:${Math.floor(s.duration%60).toString().padStart(2,'0')}`;
 $('count').textContent=s.count.toLocaleString();$('invalid').textContent=s.invalid.toLocaleString();
 $('view-title').textContent=s.session?(s.session.source==='demo'?'演示监测 · 非实测':s.session.source==='import'?'历史数据分析':'实时运行监测'):'等待数据接入';
 $('subtitle').textContent=s.session?`${s.session.started} · ${s.count.toLocaleString()} 帧 · ${s.resets} 次设备时钟重启`:`${fields.length} 通道同步解析 · 三组核心曲线 · 双误差阈值`;
 const fresh=running&&s.age!==null&&s.age<1.5;
 $('signal').className='signal '+(fresh?'ok':running?'warn':'');
 $('signal').textContent=paused?'● 画面暂停 · 采集继续':fresh?'● 数据实时更新':running?`● ${s.age===null?'等待首帧':'已有 '+s.age.toFixed(1)+' s 无新数据'}`:s.session?'● 记录已保存':'● 无数据';
 $('session-note').textContent=s.session?`会话 ${s.session.id}。${s.session.source==='demo'?'演示数据单独标记。':''}自动保存 CSV 与原始 TXT。`:'连接后自动保存完整记录。关闭网页不会停止本地服务采集。';
 const good=v&&v[6]&&v[28]&&!v[30]&&(v[26]!==5||v[27]===1);
 $('current').textContent=good?fmt(v[26]===5?v[47]:v[8]-v[2]):'—';
 $('current-note').textContent=v&&!good?'当前未执行有效跟踪':v&&v[26]===5?'TASK 3 未偏移评分误差':'实际控制目标 − 实测位置';
 $('rmse').textContent=fmt(st.rmse);$('peak').textContent=fmt(st.peak);$('over10').textContent=pct(st.over10);$('over15').textContent=`±15 mm：${pct(st.over15)} · ${st.n||0} 个有效日志点`;
 $('counter').textContent=`TASK 3 控制器计数增量：${st.controller_n||0} 次更新，超过 ±15 mm：${pct(st.controller_over15)}。`;
 $('buffer-note').textContent=s.first_seq>1?'当前画面只保留最近 20,000 帧；旧数据仍在磁盘记录中。':'';
 if(v){$('mode').textContent=`${modeName(v[26])} / ${v[27]}`;$('gains').textContent=`${fmt(v[19])} / ${fmt(v[21])} / ${fmt(v[22],3)}`;$('timing').textContent=`${v[42]} ms / ${v[44]} ms`;$('motor').textContent=`${v[25]} Hz / ${v[31]}`;fields.forEach((name,i)=>{const el=$('ch'+i);if(el)el.textContent=fmt(v[i],Number.isInteger(v[i])?0:4);});}
 if(s.error)message(s.error,true);updateButtons();
}
function samplingLabel(){const ms=Number($('sample-interval').value);return ms?`抽样间隔 ${ms} ms`:'原始日志间隔（约 100 ms）';}
function visibleRows(){const source=paused?frozen:rows;const data=sampleByInterval(source,Number($('sample-interval').value),row=>row.t);if(!data.length)return [];const window=$('window').value;if(window==='all')return data;const start=source[source.length-1].t-Number(window);let lo=0,hi=data.length;while(lo<hi){const mid=(lo+hi)>>1;if(data[mid].t<start)lo=mid+1;else hi=mid;}return data.slice(Math.max(0,lo-1));}
function errorValue(row){return row.v[26]===5?row.v[47]:row.v[8]-row.v[2];}
function plot(canvas,data,series,{threshold=null}={}){
 const dpr=window.devicePixelRatio||1,w=canvas.clientWidth,h=canvas.clientHeight;
 if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);}
 const c=canvas.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);c.fillStyle='#fff';c.fillRect(0,0,w,h);
 const left=48,right=w-14,top=12,bottom=h-24,pw=right-left,ph=bottom-top;
 if(pw<=0)return;
 let t0=data.length?data[0].t:0,t1=data.length?data[data.length-1].t:30;if(t1<=t0)t1=t0+1;
 let low=threshold===null?Infinity:-threshold,high=threshold===null?-Infinity:threshold;
 for(const r of data)for(const s of series){const v=s.value(r);low=Math.min(low,v);high=Math.max(high,v);}
 if(!Number.isFinite(low)){low=-100;high=100;}if(low===high){low-=1;high+=1;}
 const margin=Math.max((high-low)*.13,.5);low-=margin;high+=margin;
 const px=t=>left+(t-t0)/(t1-t0)*pw,py=v=>bottom-(v-low)/(high-low)*ph;
 if(threshold!==null){c.fillStyle='#edf6f0';c.fillRect(left,py(threshold),pw,py(-threshold)-py(threshold));}
 c.font='10px Segoe UI, Microsoft YaHei';c.lineWidth=1;c.setLineDash([]);
 for(let i=0;i<=4;i++){const y=top+i*ph/4;c.strokeStyle='#edf0f5';c.beginPath();c.moveTo(left,y);c.lineTo(right,y);c.stroke();c.fillStyle='#9aa7b8';c.textAlign='right';const val=high-i*(high-low)/4;c.fillText(val.toFixed(Math.abs(high-low)>20?0:1),left-9,y+3);}
 for(let i=0;i<=6;i++){const x=left+i*pw/6;c.strokeStyle='#f0f3f7';c.beginPath();c.moveTo(x,top);c.lineTo(x,bottom);c.stroke();c.fillStyle='#9aa7b8';c.textAlign='center';c.fillText((t0+i*(t1-t0)/6).toFixed(1),x,h-6);}
 if(threshold!==null){c.strokeStyle='#d36a75';c.setLineDash([5,4]);for(const bound of [-threshold,threshold]){const y=py(bound);c.beginPath();c.moveTo(left,y);c.lineTo(right,y);c.stroke();}c.setLineDash([]);}
 for(const s of series){c.beginPath();c.strokeStyle=s.color;c.lineWidth=1.7;c.setLineDash(s.dash||[]);for(let i=0;i<data.length;i++){const x=px(data[i].t),y=py(s.value(data[i]));if(i===0||data[i].t-data[i-1].t>1)c.moveTo(x,y);else c.lineTo(x,y);}c.stroke();c.setLineDash([]);}
 if(threshold!==null){c.fillStyle='#d55d69';for(const r of data){const v=series[0].value(r);if(Math.abs(v)>threshold){c.beginPath();c.arc(px(r.t),py(v),2.4,0,Math.PI*2);c.fill();}}}
 if(!data.length){c.fillStyle='#b2bdca';c.textAlign='center';c.font='12px Microsoft YaHei';c.fillText('连接设备或导入日志后显示曲线',w/2,h/2);}
 if(hover!==null&&data.length){const x=px(hover.t);c.strokeStyle='#98a8c0';c.setLineDash([3,4]);c.beginPath();c.moveTo(x,top);c.lineTo(x,bottom);c.stroke();c.setLineDash([]);}
 canvas.dataset.start=t0;canvas.dataset.end=t1;
}
function drawAll(){plotRows=visibleRows();plot($('position'),plotRows,[{value:r=>r.v[8],color:'#617188',dash:[5,4]},{value:r=>r.v[2],color:'#2864e8'}]);plot($('error'),plotRows,[{value:errorValue,color:'#2864e8'}],{threshold:Number($('limit').value)});plot($('angle'),plotRows,[{value:r=>r.v[18],color:'#8671ca'}]);}
for(const id of ['position','error','angle']){$(id).addEventListener('mousemove',e=>{if(!plotRows.length)return;const canvas=$(id),r=canvas.getBoundingClientRect();const ratio=Math.max(0,Math.min(1,(e.clientX-r.left-48)/(r.width-62)));const t=Number(canvas.dataset.start)+ratio*(Number(canvas.dataset.end)-Number(canvas.dataset.start));let lo=0,hi=plotRows.length-1;while(lo<hi){const mid=(lo+hi)>>1;if(plotRows[mid].t<t)lo=mid+1;else hi=mid;}hover=plotRows[lo];$('cursor').textContent=`${hover.t.toFixed(2)} s · 目标 ${fmt(hover.v[8])} · 实际 ${fmt(hover.v[2])} · 误差 ${fmt(errorValue(hover))} mm`;drawAll();});$(id).addEventListener('mouseleave',()=>{hover=null;$('cursor').textContent='移动鼠标查看采样值';drawAll();});}
$('refresh').onclick=ports;
$('connect').onclick=()=>{if(!$('port').value)return message('未选择串口，请插入设备并刷新列表。',true);action('/api/connect',{port:$('port').value,baud:Number($('baud').value)});};
$('disconnect').onclick=()=>action('/api/disconnect');$('demo').onclick=()=>action('/api/demo');
$('import').onclick=()=>$('file').click();$('file').onchange=async e=>{const file=e.target.files[0];if(!file)return;if(file.size>20*1024*1024)message('文件不能超过 20 MB',true);else await action('/api/import',await file.arrayBuffer());e.target.value='';};
$('csv').onclick=async()=>{
 const interval=Number($('sample-interval').value),id=session;
 if(!interval){window.location.href='/api/export/csv';return;}
 if(busy)return;setBusy(true);$('csv').disabled=true;
 try{
  const response=await fetch('/api/export/csv');if(!response.ok)throw new Error('CSV 导出失败');
  const csv=sampleCsv(await response.text(),interval);
  const url=URL.createObjectURL(new Blob(['\uFEFF',csv],{type:'text/csv;charset=utf-8'}));
  const a=document.createElement('a');a.href=url;a.download=`${id||'session'}_sampled_${interval}ms.csv`;a.click();setTimeout(()=>URL.revokeObjectURL(url),5000);
  message(`已导出 ${interval} ms 抽样 CSV，覆盖整个会话；完整原始记录仍保留。`);
 }catch(e){message(e.message,true);}finally{setBusy(false);}
};$('raw').onclick=()=>{window.location.href='/api/export/raw';};
$('sample-interval').onchange=()=>{hover=null;$('cursor').textContent='移动鼠标查看采样值';$('sampling-note').textContent=`${samplingLabel()}。只影响波形和导出的 CSV；上方指标、控制器计数及磁盘完整记录保持原采样口径。`;$('csv').textContent=Number($('sample-interval').value)?'导出抽样 CSV':'导出 CSV';drawAll();};
$('diagnostic').onclick=()=>{window.location.href='/api/export/diagnostic';};
$('pause').onclick=()=>{paused=!paused;if(paused)frozen=rows.slice();else frozen=[];$('pause').textContent=paused?'恢复实时':'暂停画面';updateStatus();drawAll();};
$('window').onchange=drawAll;$('limit').onchange=drawAll;
$('png').onclick=()=>{hover=null;drawAll();const canvases=['position','error','angle'].map($),width=Math.max(...canvases.map(c=>c.width)),scale=width/canvases[0].clientWidth;const out=document.createElement('canvas');out.width=width;out.height=canvases.reduce((s,c)=>s+c.height,0)+Math.ceil(190*scale);const ctx=out.getContext('2d');ctx.fillStyle='white';ctx.fillRect(0,0,out.width,out.height);ctx.fillStyle='#26384d';ctx.font=`bold ${18*scale}px Microsoft YaHei`;ctx.fillText(`滚珠管道平衡系统 · ${status?.session?.source==='demo'?'演示数据（非实测）':'监测曲线'}`,18*scale,30*scale);ctx.font=`${11*scale}px Microsoft YaHei`;ctx.fillStyle='#77869a';ctx.fillText(`${status?.session?.label||''} · ${new Date().toLocaleString()} · 误差线 ±${$('limit').value} mm · ${samplingLabel()}`,18*scale,53*scale);let y=75*scale;const titles=['位置跟踪 / mm   蓝色：实际位置；虚线：目标位置','跟踪误差 / mm   红点：超出阈值','电机角度误差 / °'];canvases.forEach((c,i)=>{ctx.fillStyle='#26384d';ctx.font=`bold ${12*scale}px Microsoft YaHei`;ctx.fillText(titles[i],18*scale,y);y+=10*scale;ctx.drawImage(c,0,y);y+=c.height+23*scale;});ctx.font=`${10*scale}px Microsoft YaHei`;ctx.fillStyle='#77869a';ctx.fillText('横轴为本会话相对时间（秒）。曲线为接收采样点，不保证捕获采样间的尖峰。',18*scale,out.height-12*scale);out.toBlob(blob=>{const a=document.createElement('a');const url=URL.createObjectURL(blob);a.href=url;a.download=`tracking_${session||'session'}.png`;a.click();setTimeout(()=>URL.revokeObjectURL(url),5000);});};
new ResizeObserver(()=>drawAll()).observe($('position').parentElement);
(async()=>{try{const config=await request('/api/config');fields=config.fields;$('baud').replaceChildren(...config.bauds.map(b=>{const o=document.createElement('option');o.value=b;o.textContent=b;return o;}));$('baud').value='115200';for(const [i,name]of fields.entries()){const div=document.createElement('div');div.className='channel';const label=document.createElement('span');label.textContent=`${i.toString().padStart(2,'0')} · ${name}`;const value=document.createElement('b');value.id='ch'+i;value.textContent='—';div.append(label,value);$('channels').append(div);}await ports();await poll();}catch(e){message(e.message,true);}setInterval(poll,250);})();
