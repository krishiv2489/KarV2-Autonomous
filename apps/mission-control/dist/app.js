let recording=null,duration=120
const paths={route:'M4 8a3 3 0 1 0 0-6 3 3 0 1 0 0 6M20 22a3 3 0 1 0 0-6 3 3 0 1 0 0 6M7 5h10a3.5 3.5 0 0 1 0 7H7a3.5 3.5 0 0 0 0 7h10',pen:'M4 16 17 3l4 4L8 20l-5 1zM14 6l4 4',folder:'M2 6V4h7l3 3h10v13H2z',save:'M3 3h14l4 4v14H3zM7 3v6h9V3M7 21v-8h10v8',house:'M2 11l10-9 10 9M5 9v12h14V9M10 21v-7h4v7',history:'M3 11a9 9 0 1 1 2 7M3 4v7h6M12 7v5l4 2',pulse:'M2 12h5l3-9 4 18 3-9h5',box:'M3 7l9-5 9 5v10l-9 5-9-5zM3 7l9 5 9-5M12 12v10',settings:'M3 7h4m4 0h10M3 17h10m4 0h4M7 5h4v4H7zM13 15h4v4h-4z',layers:'M2 7l10-5 10 5-10 5zM2 12l10 5 10-5M2 17l10 5 10-5',plus:'M5 12h14M12 5v14',minus:'M5 12h14',focus:'M19 12a7 7 0 1 1-14 0 7 7 0 1 1 14 0M12 2v5m0 10v5M2 12h5m10 0h5',expand:'M3 9V3h6m6 0h6v6M3 15v6h6m6 0h6v-6',camera:'M3 6h12v12H3zM15 10l6-4v12l-6-4',list:'M8 6h13M8 12h13M8 18h13M3 6h.5M3 12h.5M3 18h.5',prev:'M5 5v14M19 5 8 12l11 7z',next:'M19 5v14M5 5l11 7-11 7z',play:'M6 4l13 8-13 8z',pause:'M8 5v14M16 5v14',download:'M12 3v12m-5-5 5 5 5-5M4 16v5h16v-5',x:'M5 5l14 14M19 5 5 19',check:'M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M8 12l3 3 5-6',warn:'M8 3h8l5 5v8l-5 5H8l-5-5V8zM12 8v5m0 3v.1'}
function icon(n){return '<svg viewBox="0 0 24 24" fill="'+(n==='play'?'currentColor':'none')+'" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="'+paths[n]+'"/></svg>'}
document.querySelectorAll('[data-i]').forEach(b=>{if(b.innerText)b.setAttribute('aria-label',b.innerText);b.innerHTML=icon(b.dataset.i)+b.innerHTML})
let events=[[0,'Mission started'],[28,'Waypoint 02 reached'],[59,'Stop sign detected'],[65,'Navigation resumed'],[91,'Waypoint 04 reached'],[120,'Mission complete']],playing=false,rate=1,loop=false,follow=false,trail=[],total=0
function clock(t){return [Math.floor(t/60),Math.floor(t%60)].map(v=>String(v).padStart(2,'0')).join(':')}
let speedScale=1
function target(t){if(recording)return recording.sample(t).v;return speedScale*(t>=118||t<1||t>=59&&t<65?0:t>21&&t<35||t>82&&t<99?.083:.145)}
function velocity(t){if(recording)return recording.sample(t).v;let a=Math.max(0,Math.min(1,(t-1)/3,(120-t)/2,Math.max((61-t)/2,(t-65)/3)));return a*(target(Math.min(117,Math.max(1,t>=59&&t<61?58:t)))+speedScale*(.003*Math.sin(t*4)+.002*Math.sin(t*8)))}
for(let i=0;i<=1200;i++){total+=velocity(i/10)*.1;trail.push(total)}
// Fit the integrated synthetic wheel-speed trace to the actual route in metres.
speedScale = lengths.at(-1) / total
trail = trail.map(metres => metres * speedScale)
total *= speedScale
function progress(t){let i=Math.floor(t*10);return (trail[i]+(trail[Math.min(i+1,1200)]-trail[i])*(t*10-i))/total}
$('#logs').innerHTML=events.map(([t,n],i)=>'<button class="'+(i==2?'warn':'')+'">'+icon(i===2?'warn':i===0?'play':'check')+n+'<code>'+clock(t)+'</code></button>').join('')
let logs=[...document.querySelectorAll('#logs button')]
logs.forEach((b,i)=>b.onclick=()=>jump(events[i][0]))
let chart=$('#chart'),c=chart.getContext('2d')
function render(){if(document.body.matches('.engineering,.planning'))return;
if(document.body.classList.contains('twinmode'))renderTwin();else if(document.body.classList.contains('labmode'))renderLab();else draw();let [w,h]=size(chart,c);c.clearRect(0,0,w,h)
for(let i=0;i<=12;i++){let x=w*i/12;c.fillStyle='#212932';c.fillRect(x,18,1,h-25);if(i%2===0&& (w>465||i%4===0)){c.fillStyle='#90a1b5';c.font='12px monospace';c.textAlign=i===0?'left':i===12?'right':'center';c.fillText(clock(i*duration/12),x,11)}}
c.fillStyle='#232b33';for(let i=0;i<3;i++)c.fillRect(0,h-6-i*(h-32)/2,w,1)
let y=v=>h-6-v*(h-40)/(recording?.maxSpeed||.16)
for(let fn of [velocity,target]){c.beginPath();for(let i=0;i<=1200;i++)c.lineTo(w*i/1200,y(fn(i*duration/1200)));c.strokeStyle=fn===velocity?'#59f5d3':'#b7c6d7';c.setLineDash(fn===velocity?[]:[5,5]);c.lineWidth=1.7;c.stroke();if(fn===velocity){c.lineTo(w,h);c.lineTo(0,h);c.fillStyle='#43dfc422';c.fill()}}c.setLineDash([])
let x=time*w/duration;c.fillStyle='#52f5d0';c.fillRect(x,15,1.5,h);c.beginPath();c.arc(x,y(velocity(time)),4,0,7);c.fill()
$('#seek').value=time;$('#clock').innerHTML=clock(time)+' <span>/ '+clock(duration)+'</span>';$('#speed').textContent=velocity(time).toFixed(3)+' m/s'
let i=events.findLastIndex(e=>e[0]<=time);logs.forEach((b,j)=>b.classList.toggle('active',i==j));$('#eventCount').textContent=(i+1)+' / '+events.length;window.updateStudio?.()
}
function on(id,f){$('#'+id).onclick=f}
function pause(){cancelAnimationFrame(frameId);playing=false;$('#play').setAttribute('aria-label','Play');$('#play').innerHTML=icon('play');$('#play').title='Play'}
function jump(t){pause();time=t;render()}
let last,frameId,intervalA=null,intervalB=null
function tick(now){if(!playing)return;time=Math.min(duration,time+(now-last)*rate/1000);last=now;if(intervalB!==null&&time>=intervalB)time=intervalA;else if(time>=duration){if(loop)time=0;else pause()}render();if(playing)frameId=requestAnimationFrame(tick)}
on('play',()=>{if(playing)return pause();if(intervalB!==null&&(time<intervalA||time>=intervalB))time=intervalA;else if(time>=duration)time=0;playing=true;$('#play').setAttribute('aria-label','Pause');last=performance.now();$('#play').innerHTML=icon('pause');$('#play').title='Pause';frameId=requestAnimationFrame(tick)})
on('prev',()=>jump(events.findLast(e=>e[0]<time-.1)?.[0]??0));on('next',()=>jump(events.find(e=>e[0]>time)?.[0]??duration))
on('rate',()=>{rate=rate===4?.5:rate*2;$('#rate').textContent=rate+'×'})
$('#seek').oninput=e=>jump(+e.target.value)
function view(m){mode=m;$('#tilt').classList.toggle('active',!!m);$('#flat').classList.toggle('active',!m);zoom=1;dx=dy=0;draw()}
on('flat',()=>view(0));on('tilt',()=>view(1));on('focusMap',()=>{follow=false;$('#track').setAttribute('aria-pressed','false');view(mode)});on('expand',()=>$('main').classList.toggle('big'))
function scale(q){zoom=Math.max(.55,Math.min(3.4,zoom*q));draw()}
on('plus',()=>scale(1.22));on('minus',()=>scale(1/1.22));scene.onwheel=e=>{e.preventDefault();scale(e.deltaY>0?.9:1.1)}
let start;scene.onpointerdown=e=>{start=[e.clientX,e.clientY,dx,dy];scene.setPointerCapture(e.pointerId)}
scene.onpointermove=e=>{if(start){if(follow){follow=false;$('#track').setAttribute('aria-pressed','false')}dx=start[2]+e.clientX-start[0];dy=start[3]+e.clientY-start[1];draw()}}
scene.onpointerup=e=>{if(start&&Math.hypot(dx-start[2],dy-start[3])<5){let hit=waypoints.find(([x,y])=>Math.hypot(x-e.offsetX,y-e.offsetY)<20);if(hit)jump(hit[2])}start=null}
scene.onpointercancel=()=>start=null
$('#options').innerHTML=['Route','LiDAR scan','Equipment','Grid'].map(n=>'<label><input type=checkbox checked> '+n+'</label>').join('')
document.querySelectorAll('#options input').forEach((b,i)=>b.onchange=()=>{visible[i]=b.checked;draw()})
on('layers',()=>{$('#options').hidden=!$('#options').hidden;$('#layers').classList.toggle('active',!$('#options').hidden)})
let modal=$('dialog')
function openPanel(title,html){pause();$('#title').textContent=title;$('article').innerHTML=html;modal.showModal()}
on('close',()=>modal.close());modal.onclick=e=>{if(e.target===modal)modal.close()}
on('inspect',()=>openPanel('Front camera · Sample frame',$('.photo').outerHTML+'<p>Illustrative detection at 00:59. This static example stays visible throughout replay.</p><button id="findStop">Seek to stop sign</button>'))
$('article').onclick=e=>{if(e.target.id==='findStop'){modal.close();jump(59)}}
on('system',()=>openPanel('System overview','<b>Simulation · Read only</b><p>The browser generates all motion and scan data. No device is connected.</p><table>'+[['Compute','Raspberry Pi 5 · 4 GB'],['Motor controller','ESP32-WROOM-32'],['LiDAR','RPLIDAR A1M8'],['Drive','4WD skid steer'],['Wheel diameter','70 mm'],['Nominal track','310 mm'],['Motor commands','Disabled']].map(([a,b])=>'<tr><td>'+a+'</td><td>'+b+'</td></tr>').join('')+'</table>'))
function yawRate(t){if(recording)return recording.sample(t).omega;
 const dt=Math.min(1.6,t,120-t)
 if(!dt||!velocity(t))return 0
 const bearing=x=>{let a=pos(progress(Math.max(0,x-.7))),b=pos(progress(Math.min(120,x+.7)));return Math.atan2(b[1]-a[1],b[0]-a[0])}
 return (bearing(t-dt)-bearing(t+dt))/(2*dt)
}
function rpm(t){let v=velocity(t),omega=yawRate(t);return [-1,1,-1,1].map(i=>((v+i*.15*omega)*60/(Math.PI*.07)).toFixed(2))}
on('settings',()=>{openPanel('Replay preferences','<label>Loop playback<input id=loop type=checkbox '+(loop?'checked':'')+'></label><label>Playback speed <button id=change>'+rate+'×</button></label><p>Drag to pan the map. Select a waypoint or event to seek. Press Space to play or pause.</p>');$('#loop').onchange=e=>loop=e.target.checked;on('change',()=>{$('#rate').click();$('#change').textContent=rate+'×'})})
on('export',()=>{let a=document.createElement('a');a.href=URL.createObjectURL(new Blob(['time_s,target_m_s,simulated_m_s,FL_rpm,FR_rpm,RL_rpm,RR_rpm\n'+Array.from({length:Math.ceil(duration*10)+1},(_,i)=>{let t=Math.min(i/10,duration);return [t,target(t),velocity(t).toFixed(4),...rpm(t)].join(',')}).join('\n')],{type:'text/csv'}));a.download='KarV2-simulation.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)})
window.onkeydown=e=>{if(document.body.matches('.engineering,.planning'))return;if(e.code==='Space'&&!modal.open&&e.target.tagName!=='BUTTON'){e.preventDefault();$('#play').click()}}
new ResizeObserver(render).observe($('#graph'));render()