;(()=>{
 const M=NavigatorLab, home=M.home, layout=labLayout(),key='karv2.lab.v5',clone=structuredClone
 const labels={block:'Obstacle',keep:'Keep-out',slow:'Speed zone'},ink={block:'#ffb456',keep:'#ff7383',slow:'#77b6ff'}
 const tools=[['select','Select','focus'],['add','Waypoint','plus'],['block','Obstacle','box'],['keep','Keep-out','warn'],['slow','Speed zone','pulse']]
 const esc=s=>s.replace(/[&<>"']/g,k=>'&#'+k.charCodeAt(0)+';'),f=n=>n.toFixed(2),snap=n=>Math.round(n*10)/10,pad=n=>String(n).padStart(2,'0')
 const floor=$('#floor'),c=floor.getContext('2d')
 let job=M.demo(),world,plan,at,tool='select',tab=0,undo=[],dirty=false,tip='',timer,zoom=1,dx=0,dy=0,s=1,ox,oy,drag
 let active=false,t=0,rate=4,done=false,runLog=[],next=0,returning=false,seen=0
 function note(text){tip=text;clearTimeout(timer);timer=setTimeout(()=>{tip='';refresh()},3500);refresh()}
 function log(text){runLog.unshift([clock(t),text]);if(tab===2)rows()}
 function compose(reset=true,goBack=false){
  world=M.grid(layout,job)
  if(reset){t=0;active=false;done=false;seen=0;next=0;runLog=[];returning=false}
  if(goBack)returning=true
  let goals=returning?[]:job.points.slice(next)
  if(returning||job.back&&job.points.length)goals.push({...home,name:'Home',wait:0,action:'Visit',home:true})
  const old=plan,cur=reset?home:M.sample(old,t)
  const current=old?.edges[cur.i]
  const origin=!reset&&!goBack&&current?.kind==="Scan"?{...cur,heading:current.heading+current.angle}:cur
  const part=M.plan(world,origin,goals)
  if(!reset&&t>0){
   const past=old.edges.slice(0,cur.i),edge=old.edges[cur.i]
   if(edge&&t>edge.t)past.push({...edge,b:{x:cur.x,y:cur.y},end:t,length:cur.d-edge.d,angle:cur.heading-edge.heading})
   const history=old.arrivals.slice(0,seen)
   if(!goBack&&edge&&['Wait','Scan'].includes(edge.kind)){
    const extra=edge.end-t
    past.push({...edge,a:cur,t,heading:cur.heading,angle:edge.heading+edge.angle-cur.heading})
    for(const k of part.edges){k.t+=extra;k.end+=extra}
    for(const k of part.arrivals)k.t+=extra
    part.duration+=extra
   }
   for(const k of part.edges){k.t+=t;k.end+=t;k.d+=cur.d}
   for(const k of part.arrivals)k.t+=t
   part.edges=past.concat(part.edges);part.arrivals=history.concat(part.arrivals)
   part.length+=cur.d;part.duration+=t;part.start=home
  }
  plan=part
  if(!world.free(cur))plan.blocked='current position'
  if(plan.blocked){active=false;log('No path to '+plan.blocked)}
  else if(!reset)log(goBack?'Returning home':'Route recalculated')
  $('#missionName').value=job.name;$('#cruise').value=job.speed;$('#backHome').checked=job.back
  $('#revert').disabled=!undo.length
  rows();refresh()
 }
 function modify(fn,reset=false){
  let copy=clone(job);fn(copy)
  try{M.validate(copy)}catch(e){note(e.message);return false}
  undo.push(job);if(undo.length>40)undo.shift()
  job=copy;dirty=true;compose(reset||done||!t);return true
 }
 function refresh(){
  at=M.sample(plan,t)
  let state=plan.blocked?'Blocked':done?'Complete':active?(returning?'Returning':at.kind):t?'Paused':job.points.length?'Ready':'Draft'
  $('#runState').textContent=state;$('#runState').style.color=plan.blocked?'#ff9091':''
  $('#distance').textContent=plan.blocked?'—':f(Math.max(0,plan.length-at.d))+' m'
  $('#eta').textContent=plan.blocked?'—':clock(Math.ceil(Math.max(0,plan.duration-t)))
  $('#currentSpeed').textContent=f(active?at.v:0)+' m/s'
  let label=done?'Run again':active?'Pause':t?'Resume':'Start run'
  if($('#startPlan').dataset.label!==label){$('#startPlan').innerHTML=icon(active?'pause':'play')+label;$('#startPlan').dataset.label=label}
  $('#startPlan').disabled=!!plan.blocked||(!done&&!plan.duration)
  $('#homeNow').disabled=returning||M.dist(at,home)<.01
  $('#reviewPlan').disabled=!!plan.blocked||!plan.duration
  $('#mhint').textContent=plan.blocked?'No route to '+plan.blocked+' · Move a stop or clear the path':tip||(tool==='select'?'Drag to move · Select a marker to edit':tool==='add'?'Tap open floor to add a waypoint':'Drag a rectangle or tap to place a zone')
  $('#mhint').classList.toggle('bad',!!plan.blocked)
  drawMap()
 }
 function pauseRun(){if(active){active=false;log('Paused');refresh()}}
 let last=performance.now()
 function frame(now){
  if(active){
   t=Math.min(plan.duration,t+rate*Math.min(.15,(now-last)/1000))
   while(seen<plan.arrivals.length&&plan.arrivals[seen].t<=t){
    const a=plan.arrivals[seen++],p=a.dest
    if(!p.home)next++
    log('Reached '+p.name+(p.wait?' · '+p.action+' '+p.wait+' s':''))
    if(p.action==='Review'){t=a.t;active=false;log('Review requested');break}
    rows()
   }
   if(t>=plan.duration){active=false;done=true;log('Mission complete')}
   refresh()
  }
  last=now;requestAnimationFrame(frame)
 }
 function rows(){
  const list=$('#mrows')
  document.querySelectorAll('#mtabs button').forEach((b,i)=>b.classList.toggle('active',i===tab))
  const homeRow=label=>'<div class="mrow"><b>'+icon('house')+'</b><span>'+label+'<small>West staging area</small></span></div>'
  if(!tab){
   list.innerHTML=homeRow('Home')+job.points.map((p,i)=>'<button class="mrow '+(next===i&&!returning?'next':'')+'" data-index="'+i+'"><b>'+(i<next?icon('check'):pad(i+1))+'</b><span>'+esc(p.name)+'<small>'+p.action+(p.wait?' · '+p.wait+' s':'')+' · '+f(p.x)+', '+f(-p.y)+' m</small></span><i>'+icon('pen')+'</i></button>').join('')+((job.back&&job.points.length)||returning?homeRow('Return home'):'')+'<button class="madd" id="addStop">'+icon('plus')+'Add waypoint</button>'
   on('addStop',()=>{choose('add');floor.scrollIntoView({block:'nearest'})})
  }else if(tab===1)list.innerHTML=job.zones.map((z,i)=>'<button class="mrow zone" data-index="'+i+'"><b style="color:'+ink[z.type]+'">'+icon(z.type==='keep'?'warn':z.type==='slow'?'pulse':'box')+'</b><span>'+labels[z.type]+(z.type==='slow'?' · '+f(z.speed)+' m/s':'')+'<small>'+f(z.b)+' × '+f(z.d)+' m</small></span><i>'+icon('pen')+'</i></button>').join('')||'<p class="mlog">Choose a zone tool to begin.</p>'
  else list.innerHTML=runLog.map(([ts,text])=>'<div class="mlog"><code>'+ts+'</code>'+esc(text)+'</div>').join('')||'<p class="mlog">Start a run to record events.</p>'
  list.querySelectorAll('[data-index]').forEach(b=>b.onclick=()=>edit(tab===1,+b.dataset.index))
 }
 function choose(key){
  tool=key;tip='';floor.style.cursor=key==='select'?'grab':'crosshair'
  document.querySelectorAll('[data-tool]').forEach(b=>b.classList.toggle('active',b.dataset.tool===key))
  if(key!=='select')tab=key==='add'?0:1
  rows();refresh()
 }
 function edit(zone,i){
  pauseRun()
  const group=zone?'zones':'points',arr=job[group],p=arr[i]
  const field=(k,label,v,min,max,step=.1)=>'<label>'+label+'<input name="'+k+'" value="'+v+'" type="number" required min="'+min+'" max="'+max+'" step="'+step+'"></label>'
  let html='<form class="mform" id="editor">'
  if(!zone)html+='<label>Stop name<input name="label" required maxlength="48" value="'+esc(p.name)+'"></label>'
  html+=field('x',zone?'Left edge X · m':'X · m',p.x,-6.6,6.6)+field('y',zone?'Top edge Y · m':'Y · m',-p.y,-4.3,4.3)
  if(zone){
   html+=field('width','Width · m',p.b,.2,13.2)+field('depth','Depth · m',p.d,.2,8.6)
   if(p.type==='slow')html+=field('speed','Speed cap · m/s',p.speed,.01,.3,.01)
  }else{
   html+='<label>Action<select name="task">'+['Visit','Scan','Wait','Review'].map(k=>'<option '+(k===p.action?'selected':'')+'>'+k+'</option>').join('')+'</select></label>'+field('wait','Duration · s',p.wait||4,1,300,1)+field('order','Visit order',i+1,1,arr.length,1)
  }
  html+='<p>Origin at lab centre. Positive X is right and positive Y is up. '+(zone?'Zone edits replan from the current position.':'Editing stops resets the run. Review pauses until you resume.')+'</p><p id="editError" role="alert"></p><div class="line"><button type="button" class="remove" id="removeItem">Remove</button><button type="submit" class="bright">Apply changes</button></div></form>'
  openPanel(zone?labels[p.type]:'Waypoint '+pad(i+1),html)
  const form=$('#editor')
  if(!zone){let a=form.elements.task;a.onchange=()=>form.elements.wait.parentElement.style.display=['Scan','Wait'].includes(a.value)?'flex':'none';a.onchange()}
  on('removeItem',()=>{modify(m=>m[group].splice(i,1),!zone);modal.close();choose('select')})
  form.onsubmit=e=>{
   e.preventDefault()
   const v=Object.fromEntries(new FormData(form)),q={...p,x:+v.x,y:-v.y}
   if(zone){q.b=+v.width;q.d=+v.depth;if(q.type==='slow')q.speed=+v.speed}
   else Object.assign(q,{name:v.label.trim(),action:v.task,wait:['Scan','Wait'].includes(v.task)?+v.wait:0})
   if(!modify(m=>{m[group].splice(i,1);m[group].splice(zone?i:v.order-1,0,q)},!zone)){$('#editError').textContent='Check name, dimensions and lab boundary.';return}
   modal.close();choose('select')
  }
 }
 function xy(q){return [ox+q.x*s,oy+q.y*s]}
 function line(arr,color,width=1){
  c.beginPath();arr.forEach(q=>c.lineTo(...xy(q)));c.strokeStyle=color;c.lineWidth=width;c.stroke()
 }
 function rect(r,fill,stroke){
  const [x,y]=xy(r)
  c.fillStyle=fill;c.fillRect(x,y,r.b*s,r.d*s)
  if(stroke){c.lineWidth=1;c.strokeStyle=stroke;c.strokeRect(x,y,r.b*s,r.d*s)}
 }
 function mark(point,label,color){
  const [x,y]=xy(point),r=s<30?9:13
  c.beginPath();c.arc(x,y,r,0,Math.PI*2);c.fillStyle='#102831';c.fill();c.strokeStyle=color;c.lineWidth=2;c.stroke()
  c.font='bold '+(r===9?10:13)+'px monospace';c.fillStyle=color;c.textAlign='center';c.textBaseline='middle';c.fillText(label,x,y+1)
 }
 function zoneShape(z){
  let col=ink[z.type],[x,y]=xy(z),w=z.b*s,h=z.d*s
  c.save();rect(z,col+'32',col);c.beginPath();c.rect(x,y,w,h);c.clip()
  c.strokeStyle=col+'66';c.lineWidth=1.4
  for(let k=-h;k<w;k+=9){c.beginPath();c.moveTo(x+k,y+h);c.lineTo(x+k+h,y);c.stroke()}
  if(z.type==='block'){c.strokeStyle=col;c.beginPath();c.moveTo(x,y);c.lineTo(x+w,y+h);c.moveTo(x+w,y);c.lineTo(x,y+h);c.stroke()}
  c.restore()
  if(w>65&&h>35&&z.type!=='block'){
   c.fillStyle='#111f2f';c.fillRect(x+2,y+2,Math.min(w-4,72),18)
   c.fillStyle=col;c.font='bold 11px monospace';c.textAlign='left';c.textBaseline='middle';c.fillText(z.type==='slow'?f(z.speed)+' m/s':'KEEP OUT',x+5,y+11)
  }
 }
 function drawMap(){
  if(!document.body.classList.contains('planning'))return
  const [w,h]=size(floor,c);if(!w||!h)return
  s=Math.min((w-52)/13.4,(h-78)/8.8)*zoom;ox=w/2+dx;oy=h/2-6+dy
  c.clearRect(0,0,w,h);c.lineCap='round';c.lineJoin='round'
  rect({x:-6.7,y:-4.4,b:13.4,d:8.8},'#1d3041')
  for(let i=-40;i<=40;i++){
   line([{x:i/2,y:-20},{x:i/2,y:20}],i%2?'#91b4d212':'#91b4d21c')
   line([{x:-30,y:i/2},{x:30,y:i/2}],i%2?'#91b4d212':'#91b4d21c')
  }
  for(const z of layout){
   if(z.type==='wall'){rect(z,'#91a6b8','#a2b6c9');continue}
   rect(z,'#405569','#6a8297')
   if(z.type==='rack')for(let k=0;k<4;k++)rect({x:z.x+.06,y:z.y+.06+k*.28,b:z.b-.12,d:.19},'#60788e')
   else if(z.type==='desk')for(let k=0;k<z.b-.55;k+=.76){
    rect({x:z.x+.1+k,y:z.y+.1,b:.48,d:.19},'#192735','#718396')
    rect({x:z.x+.15+k,y:z.y+.39,b:.37,d:.14},'#283747')
   }else for(let k of [.18,.75])rect({x:z.x+z.b*k,y:z.y,b:.05,d:z.d},'#7d93a6')
  }
  if(s>32){
   c.textAlign='center';c.textBaseline='middle';c.fillStyle='#9bb0c5a1';c.font='600 11px system-ui'
   for(const [x,y,text] of [[-4.5,-.3,'WORKSHOP'],[-1.3,-3.05,'STORAGE'],[1.2,1.7,'LAB  02'],[4.45,1.5,'LAB  03']])c.fillText(text,...xy({x,y}))
  }
  job.zones.forEach(zoneShape);if(drag?.box)zoneShape(drag.box)
  let path=plan.edges.map(e=>e.b)
  line([home,...path.slice(0,at.i),at],'#628096',3)
  let r=plan.arrivals.at(-1)?.dest.home?plan.arrivals.at(-2)?.t||0:Infinity
  let cut=plan.edges.findIndex(e=>e.t>=r);if(cut<0)cut=path.length
  c.shadowColor='#2affcf66';c.shadowBlur=8;line([at,...path.slice(at.i,cut)],'#5ff7cd',3);c.shadowBlur=0
  if(cut<path.length){c.setLineDash([6,7]);line([at.i>=cut?at:path[cut-1],...path.slice(Math.max(at.i,cut))],'#aad0f3',2);c.setLineDash([])}
  mark(home,'H','#a4d5ff')
  job.points.forEach((p,i)=>mark(p,pad(i+1),next>i||returning?'#92a6b6':plan.blocked===p.name?'#ff8590':'#63f5cf'))
  if(t>0){
   c.save();c.translate(...xy(at));c.rotate(at.heading)
   c.fillStyle='#f5ffff';c.strokeStyle='#0b3c45';c.lineWidth=2
   c.beginPath();c.moveTo(14,0);c.lineTo(-9,-10);c.lineTo(-5,0);c.lineTo(-9,10);c.closePath();c.fill();c.stroke();c.restore()
  }
  if(drag?.moving)mark(drag.at,'+',world.free(drag.at)?'#fff':'#ff8899')
  $('#ruler').style.width=s+'px'
 }
 const loc=e=>({x:snap((e.offsetX-ox)/s),y:snap((e.offsetY-oy)/s)})
 function hit(q){
  let index=job.points.findIndex(p=>M.dist(q,p)<=Math.max(.16,14/s))
  if(index!==-1)return {index,zone:false}
  index=job.zones.findLastIndex(z=>M.inside(q,z))
  return index===-1?null:{index,zone:true}
 }
 function rectangle(a,b){
  let x=Math.min(a.x,b.x),y=Math.min(a.y,b.y),w=snap(Math.abs(b.x-a.x)),h=snap(Math.abs(b.y-a.y))
  if(w<.2&&h<.2){x=snap(a.x-.4);y=snap(a.y-.4);w=h=.8}
  return {x,y,b:Math.max(.2,w),d:Math.max(.2,h),type:tool,...tool==='slow'?{speed:.06}:{}}
 }
 floor.onpointerdown=e=>{
  if(!e.isPrimary||e.button!==0)return
  floor.setPointerCapture(e.pointerId)
  let q=loc(e)
  drag={q,px:e.offsetX,py:e.offsetY,dx,dy,hit:tool==='select'?hit(q):null}
 }
 floor.onpointermove=e=>{
  if(!drag||!e.isPrimary)return
  const x=e.offsetX-drag.px,y=e.offsetY-drag.py,q=loc(e)
  if(Math.hypot(x,y)<5&&!drag.moved)return
  drag.moved=true
  if(tool==='select'){
   if(!drag.hit){dx=drag.dx+x;dy=drag.dy+y}
   else if(drag.hit.zone){const z=job.zones[drag.hit.index];drag.box={...z,x:snap(z.x+x/s),y:snap(z.y+y/s)}}
   else{drag.moving=true;drag.at=q}
  }else if(tool!=='add')drag.box=rectangle(drag.q,q)
  drawMap()
 }
 floor.onpointercancel=()=>{drag=null;drawMap()}
 floor.onpointerup=e=>{
  if(!drag||!e.isPrimary)return
  const g=drag,q=loc(e);drag=null;drawMap()
  if(tool==='select'&&!g.moved){if(g.hit)edit(g.hit.zone,g.hit.index);return}
  if(tool==='add'||g.moving){
   if(!world.free(q))return note('Choose open floor at least 0.30 m from obstacles.')
   if(job.points.some((a,i)=>i!==g.hit?.index&&M.dist(q,a)<.4)||M.dist(home,q)<.4)return note('Choose a distinct stop at least 0.40 m away.')
   tab=0;modify(m=>{if(g.moving)Object.assign(m.points[g.hit.index],q);else m.points.push({...q,name:'Waypoint '+pad(m.points.length+1),wait:0,action:'Visit'})},true)
   return
  }
  if(tool==='select'&&!g.box)return
  const z=g.box||rectangle(g.q,q);tab=1
  if(modify(m=>{if(g.hit)m.zones[g.hit.index]=z;else m.zones.push(z)}))choose('select')
 }
 function zoomBy(k){zoom=Math.max(.65,Math.min(3.2,zoom*k));drawMap()}
 floor.onwheel=e=>{e.preventDefault();zoomBy(e.deltaY<0?1.09:1/1.09)}
 on('closer',()=>zoomBy(1.2));on('farther',()=>zoomBy(1/1.2))
 on('fit',()=>{zoom=1;dx=dy=0;drawMap()})
 function records(){return JSON.parse(localStorage.getItem(key)||'[]')}
 function load(m){
  if(dirty&&!confirm('Replace unsaved mission edits?'))return
  job=clone(M.validate(m));undo=[];dirty=false;tab=0;zoom=1;dx=dy=0;modal.close();compose();choose('select')
 }
 on('comparePlan',()=>{
  pauseRun()
  if(!job.points.length)return openPanel('Compare simulations','Add a waypoint to compare route options.')
  openPanel('Compare simulations','<p>Each option starts at home with the same stops and zones. Travel time includes turns and planned waits. Select an alternative to reset the simulation and apply it to your draft.</p><div id=compareRows></div><small>Simulated motion only. Acceleration, traction and motor limits are excluded.</small>')
  const variants=[['Current plan',job.speed,job.back],['Lower cruise',Math.max(.02,Math.round(job.speed*75)/100),job.back],['Higher cruise',Math.min(.30,Math.round(job.speed*125)/100),job.back],[job.back?'Finish at last stop':'Return home',job.speed,!job.back]]
  const results=variants.filter(([,speed,back],i)=>!i||speed!==job.speed||back!==job.back).map(([label,speed,back])=>{
   const alt={...job,speed,back},goals=alt.points.slice()
   if(back)goals.push({...home,name:'Home',action:'Visit',wait:0,home:true})
   return {label,speed,back,route:M.plan(M.grid(layout,alt),home,goals)}
  })
  const longest=Math.max(1,...results.map(r=>r.route.duration))
  results.forEach(({label,speed,back,route},i)=>{
   const b=document.createElement('button')
   b.disabled=!i||!!route.blocked
   b.innerHTML='<div>'+label+' · '+f(speed)+' m/s</div><b>'+(route.blocked?'Blocked':clock(Math.ceil(route.duration)))+'</b><span style="width:'+100*route.duration/longest+'%"></span><small>'+f(route.length)+' m</small>'
   b.onclick=()=>{modify(m=>{m.speed=speed;m.back=back},true);modal.close();note('Plan updated · Undo to restore')}
   $('#compareRows').append(b)
  })
 })
 on('savePlan',()=>{
  pauseRun()
  openPanel('Save mission','<form class="mform" id="snapshot"><label>Name<input required maxlength="48" name="title" value="'+esc(job.name)+'"></label><p>Snapshots stay in this browser. Export JSON from Library for another device.</p><p id="editError"></p><button class="bright">Save snapshot</button></form>')
  $('#snapshot').onsubmit=e=>{
   e.preventDefault();const name=new FormData(e.target).get('title').trim()
   if(!name){$('#editError').textContent='Enter a name.';return}
   try{localStorage.setItem(key,JSON.stringify([{date:new Date().toISOString(),m:{...job,name}},...records()]))}
   catch{$('#editError').textContent='Browser storage unavailable. Export JSON instead.';return}
   job.name=name;$('#missionName').value=name;dirty=false;modal.close();note('Saved in this browser')
  }
 })
 on('library',()=>{
  pauseRun();openPanel('Mission library','<a href="monitor.html" target="_blank" rel="noopener" style="color:var(--teal)">Open ROS 2 sensor console ↗</a><div id="mlist"></div><div class="mform"><button id="inspectOdom">Inspect ROS 2 odometry</button><a href="KarV2-integration.zip" download style="color:var(--teal)">Download integration kit · ZIP</a></div><div class="mform"><p>Offline lab missions · Coordinates in metres, JSON Y increases downwards.</p><button id="downloadMission">Export mission JSON</button><label>Import JSON<input type="file" id="readMission" accept=".json"></label><p id="editError"></p></div>')
  let stored=[];try{stored=records()}catch{}
  for(let {m,date} of [{m:M.demo()},...stored]){
   const el=document.createElement('div');el.className='mlib'
   el.innerHTML='<span>'+esc(m.name)+'<small>'+(date?new Date(date).toLocaleString():'Example')+' · '+m.points.length+' stops</small></span><button>Load</button>'
   el.querySelector('button').onclick=()=>load(m);$('#mlist').append(el)
  }
  on('inspectOdom',()=>{
   modal.close()
   openPanel('ROS 2 · Odometry','<div class="mform"><p>Read-only · Wheel odometry in its recorded frame. Files stay in this tab.</p><p>Run the recorder from the integration kit in a sourced ROS 2 shell.</p><code>python3 bridge/record_odom.py run.json</code><input type="file" id="odomFile" accept=".json" aria-label="Open odometry capture"><p id="odomInfo"></p><canvas hidden id="odomPlot" width="800" height="380" style="width:100%;background:#08111b"></canvas><input hidden type="range" min="0" id="odomTime" aria-label="Odometry sample"><p id="odomDetail"></p></div>')
   bindOdom()
  })
  on('downloadMission',()=>{
   const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([JSON.stringify({schema:'karv2.lab.v1',mission:job},null,2)],{type:'application/json'}));a.download='KarV2-mission.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1200)
  })
  $('#readMission').onchange=async e=>{
   try{const file=e.target.files[0];if(!file||file.size>128000)throw Error()
    const data=JSON.parse(await file.text());if(data.schema!=='karv2.lab.v1')throw Error();load(data.mission)
   }catch{$('#editError').textContent='Invalid file. Use a KarV2 lab JSON export under 128 KB.'}
  }
 })
 $('#toolbox').innerHTML=tools.map(([k,name,svg])=>'<button data-tool="'+k+'">'+icon(svg)+name+'</button>').join('')+'<button id="revert">'+icon('history')+'Undo</button>'
 document.querySelectorAll('[data-tool]').forEach(b=>b.onclick=()=>choose(b.dataset.tool))
 document.querySelectorAll('#mtabs button').forEach((b,i)=>b.onclick=()=>{tab=i;rows()})
 $('#missionName').onchange=e=>{job.name=e.target.value.trim()||'Untitled mission';e.target.value=job.name;dirty=true}
 $('#backHome').onchange=e=>modify(m=>m.back=e.target.checked,true)
 $('#cruise').onchange=e=>{if(!modify(m=>m.speed=+e.target.value))e.target.value=job.speed}
 on('revert',()=>{
  if(!undo.length)return
  const old=undo.pop(),restart=JSON.stringify(old.points)!==JSON.stringify(job.points)||old.back!==job.back
  job=old;dirty=true;compose(restart||done||!t);choose('select')
 })
 on('fresh',()=>{pauseRun();load({name:'New mission',speed:.12,back:false,points:[],zones:[]})})
 $('#startPlan').addEventListener('pauseplan',pauseRun)
 on('startPlan',()=>{
  if(active)return pauseRun()
  if(done)compose()
  active=true;log(t?'Resumed':'Simulation started');refresh()
 })
 on('restart',()=>{compose();choose('select')})
 on('homeNow',()=>{active=true;done=false;tab=0;compose(false,true)})
 on('simRate',()=>{rate=rate===16?1:rate*2;$('#simRate').textContent=rate+'×'})
 function hide(){
  pauseRun();document.body.classList.remove('planning');$('#missions').classList.remove('active')
 }
 on('missions',()=>{
  pause();spinOff();document.body.classList.remove('wide','engineering','labmode','twinmode')
  document.body.classList.add('planning')
  document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('active',b.id==='missions'))
  refresh()
 })
 $('header').addEventListener('click',e=>{
  const b=e.target.closest('button')
  if(!document.body.classList.contains('planning')||!b||b.id==='missions')return
  if(['system','commands'].includes(b.id))pauseRun();else hide()
 },true)
 document.addEventListener('visibilitychange',()=>{if(document.hidden)pauseRun()})
 new ResizeObserver(drawMap).observe(floor)
 on('reviewPlan',()=>{
  const frozen=clone(plan),sample=t=>M.sample(frozen,t)
  recording={sample,maxSpeed:.32,pose:t=>{const p=sample(t);return [p.x,p.y,p.heading,p.i+1]},
   line:[[home.x,home.y],...frozen.edges.map(e=>[e.b.x,e.b.y])],stops:frozen.arrivals.map(a=>a.t),
   objects:layout.concat(job.zones.filter(z=>z.type==='block').map(z=>({...z,z:.45,type:'crate'}))),
   turns:t=>{const p=sample(t);return [-1,1,-1,1].map(side=>{const angle=-(p.d-side*.15*p.heading)/.035;return [Math.cos(angle),Math.sin(angle)]})}}
  duration=frozen.duration;time=0;events=[[0,'Mission started'],...frozen.arrivals.map(a=>[a.t,a.dest.name+' · '+a.dest.action]),[duration,'Mission complete']]
  $('#logs').innerHTML=events.map(([t,n])=>'<button>'+icon('check')+esc(n)+'<code>'+clock(t)+'</code></button>').join('')
  logs=[...document.querySelectorAll('#logs button')];logs.forEach((b,i)=>b.onclick=()=>jump(events[i][0]))
  $('#seek').max=duration;$('#seek').step='any'
  $('.maphead h1').textContent=job.name
  $('.ends small:last-child').textContent=clock(duration)
  for(let i=0;i<=600;i++)samples[i]=rpm(i*duration/600).map(Number)
  document.body.classList.add('fromMission')
  hide();go('replay');view(1);render()
 })
 compose();choose('select');$('#missions').click();requestAnimationFrame(frame)
})()
if(location.hash==='#sample-stop'){
 $('#replay').click()
 $('#incident').click()
}
