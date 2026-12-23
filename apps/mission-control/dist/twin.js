const components=[
 ['LiDAR','RPLIDAR A1M8','pulse','The scan uses the lab layout at the replay position. The rings show a schematic scan plane.'],
 ['Camera','ESP32-CAM','camera','The camera angle is illustrative. Use the sample frame in Replay to inspect the STOP sign.'],
 ['Ultrasonic','HC-SR04 pair','pulse','Proposed front mounts. Readings use a centre ray per sensor. Actual beam width and crosstalk need testing.'],
 ['ToF','VL53L0X','focus','Proposed low, front-centre mount. The range is a geometric estimate without optical noise.'],
 ['IMU','Inertial sensor','history','Yaw is derived from the simulated path. Roll, pitch and accelerometer outputs are unavailable.'],
 ['Drivetrain','Four-wheel drive','settings','Wheel rotation integrates estimated RPM. Both wheels on a side share the same estimate.'],
 ['Compute','Control electronics','box','Board locations are illustrative. No firmware, power or thermal telemetry is connected.'],
 ['Chassis','Aluminium frame','layers','Dimensions use the handoff. Sensor brackets and deck placement are conceptual.']
]
const anchors=[[0,0,149,112],[152,0,121,64],[177,-75,77,16],[178,0,46,-10],[88,49,104,68],[110,-177,35,0],[-100,0,114,62],[0,-115,50,0]]
const viewer=$('#model'),pen=viewer.getContext('2d'),offscreen=document.createElement('canvas')
const obstacles=labLayout()
let az=.86,elev=.52,mag=1,part=0,spread=0,showCoverage=true,spin=false,faces=buildVehicle(0),hitMap,renderKey='',ratio
const rotation=[[0,0,0,0]]
for(let i=1;i<=1200;i++)rotation.push(rpm(i/10).map((v,j)=>rotation[i-1][j]-v*Math.PI/300))
function scanRay(a,x=0,y=0){
 const [cx,cy,dir]=(recording?recording.pose(time):pos(progress(time))),u=Math.cos(dir+a)||1e-8,v=Math.sin(dir+a)||1e-8
 const rx=cx+x*Math.cos(dir)-y*Math.sin(dir),ry=cy+x*Math.sin(dir)+y*Math.cos(dir)
 let nearest=5.6
 for(let item of (recording?.objects||obstacles)){
  const A=(item.x-rx)/u,B=(item.x+item.b-rx)/u,C=(item.y-ry)/v,D=(item.y+item.d-ry)/v
  const n=Math.max(Math.min(A,B),Math.min(C,D))
  if(n>0&&n<nearest&&n<=Math.min(Math.max(A,B),Math.max(C,D)))nearest=n
 }
 return nearest
}
function sensors(){
 let rays=Array.from({length:180},(_,i)=>scanRay(i*Math.PI/90))
 let left=scanRay(0,.179,-.075),right=scanRay(0,.179,.075),tof=scanRay(0,.178)
 const range=(v,max)=>v>=max?'No return':v.toFixed(2)+' m'
 return {rays,left:range(left,4),right:range(right,4),tof:range(tof,2),near:range(Math.min(...rays),5.6),front:range(rays[0],5.6)}
}
$('#partList').innerHTML=components.map(([name,,svg])=>'<button>'+icon(svg)+name+'</button>').join('')
const partButtons=Array.from(document.querySelectorAll('#partList button'))
partButtons.forEach((b,i)=>b.onclick=()=>selectPart(i))
function selectPart(i){
 part=i
 partButtons.forEach((b,j)=>{b.classList.toggle('active',j===i);b.setAttribute('aria-pressed',j===i)})
 $('#partTitle').textContent=components[i][1]
 $('#kind').textContent=i===2||i===3?'Proposed':i>=6?'Reference':'Simulated'
 $('#explain').textContent=components[i][3]
 $('#pin').textContent=components[i][0]
 $('#diagnose').textContent=i===5?'Open wheel telemetry':i>5?'System overview':'Sensor diagnostics'
 renderTwin()
}
function populate(){
 const s=sensors(),wheel=rpm(time)
 const data=[
 ['Nearest return',s.near,'Forward',s.front,'Scan plane','360°','Demo rays','180'],
 recording?['Source','None','Input','Simulation','Event','—','Event time','—']:['Source','Sample','Input','Still image','Event','STOP','Event time','00:59'],
 ['Left',s.left,'Right',s.right,'Demo limit','4 m','Direction','Forward'],
 ['Forward',s.tof,'Demo limit','2 m','Position','Centre','Model','Single ray'],
 ['Yaw rate',yawRate(time).toFixed(2)+' rad/s','Heading',(-(recording?recording.pose(time):pos(progress(time)))[2]*180/Math.PI).toFixed(1)+'°','Roll','Unavailable','Pitch','Unavailable'],
 ['Left',wheel[0]+' RPM','Right',wheel[1]+' RPM','Diameter','70 mm','Wheelbase','220 mm'],
 ['Host','Pi 5 · 4 GB','MCU','ESP32','Middleware','ROS 2','Drivers','4 × BTS7960'],
 ['Body length','340 mm','Body width','240 mm','Track','310 mm','Wheelbase','220 mm']
 ][part]
 $('#partData').innerHTML=[0,2,4,6].map(j=>'<div><small>'+data[j]+'</small><b>'+data[j+1]+'</b></div>').join('')
}
function renderTwin(){
 let [w,h]=size(viewer,pen);if(!w||!h)return
 let ca=Math.cos(az),sa=Math.sin(az),ce=Math.cos(elev),se=Math.sin(elev)
 let s=mag*Math.min(w/(spread?740:610),(h-95)/(spread?570:455))
 let mid=w*.475,center=h*.52
 function project(x,y,z){let d=x*ca-y*sa;return [mid+(x*sa+y*ca)*s,center+(d*se-(z-72-24*spread)*ce)*s,(d*ce+(z-72)*se)*s]}
 let c=pen
 c.clearRect(0,0,w,h)
 function path(points,col,wide=1,fill=false){
  c.beginPath();for(let point of points){let [x,y]=project(...point);c.lineTo(x,y)}
  if(fill){c.fillStyle=col;c.fill()}else{c.strokeStyle=col;c.lineWidth=wide;c.stroke()}
 }
 function arc(r,z=0,start=0,end=2*Math.PI,x=0,y=0){return Array.from({length:97},(_,i)=>[x+r*Math.cos(start+(end-start)*i/96),y+r*Math.sin(start+(end-start)*i/96),z])}
 if(elev>.12)for(let i=-25;i<=25;i++){
   path([[i*50,-1250,0],[i*50,1250,0]],'#85aac51a')
   path([[-1250,i*50,0],[1250,i*50,0]],'#85aac51a')
 }
 c.save();c.translate(mid,center+(72+24*spread)*s*ce);c.scale(1,Math.max(.09,se))
 let shade=c.createRadialGradient(0,0,s*72,0,0,s*250)
 shade.addColorStop(0,'#020913eb');shade.addColorStop(1,'#02091300')
 c.fillStyle=shade;c.fillRect(-260*s,-260*s,520*s,520*s);c.restore()
 path(arc(250+spread*35),'#65869c6b')
 for(let a=0;a<120;a++){let r=250+spread*35;path([[Math.cos(a*.05236)*r,Math.sin(a*.05236)*r,0],[Math.cos(a*.05236)*(r+(a%5?4:10)),Math.sin(a*.05236)*(r+(a%5?4:10)),0]],'#89a9bb90')}
 if(showCoverage){
  if(part===0){
   let z=123+112*spread
   for(let radius of [150,222,288])path(arc(radius,z),'#4afbdd55')
   for(let i=0;i<72;i++){let a=i*Math.PI/36;path([[48*Math.cos(a),48*Math.sin(a),z],[288*Math.cos(a),288*Math.sin(a),z]],'#45ffd51c')}
   path(arc(288,z),'#45ffcd0d',1,true)
  }
  if(part===1||part===2||part===3){
   for(let y of part===2?[-75,75]:[0]){
    let a=[0,.52,.21,.09][part],z=anchors[part][2]+spread*anchors[part][3]
    let pts=[[165,y,z],...arc(180,z,-a,a,165,y),[165,y,z]]
    path(pts,'#61ffe026',1,true);path(pts,'#51f6d193')
   }
  }
  if(part===4)path(arc(82,104+68*spread,0,Math.PI*1.7,88,49),'#5ff8d5',2)
 }
 const index=Math.min(1199,Math.floor(time*10)),frac=time*10-index
 const turns=recording?recording.turns(time):rotation[index].map((v,i)=>{let a=v+(rotation[index+1][i]-v)*frac;return [Math.cos(a),Math.sin(a)]})
 const key=[w,h,part,az,elev,spread,mag,...turns.flat()].join(',')
 if(key!==renderKey){
  ratio=Math.min(1.65,1450/w)
  offscreen.width=Math.round(w*ratio);offscreen.height=Math.round(h*ratio)
  const result=raster(offscreen.width,offscreen.height,faces,(...v)=>project(...v).map(n=>n*ratio),turns,part)
  hitMap=result.ids;offscreen.getContext('2d').putImageData(result.pixels,0,0);renderKey=key
 }
 c.drawImage(offscreen,0,0,w,h)
 let [xx,yy,zz,extra]=anchors[part]
 let [x,y]=project(xx,yy-(part===5?58*spread:0),zz+extra*spread)
 let endX=Math.max(58,Math.min(w-104,x+(x>mid?1:-1)*w*.14)),endY=Math.max(96,Math.min(h-80,y-56))
 c.beginPath();c.moveTo(x,y);c.lineTo(endX,endY);c.strokeStyle='#6effdb';c.lineWidth=1.2;c.stroke()
 c.beginPath();c.arc(x,y,4,0,7);c.fillStyle='#63f8d3';c.fill()
 let pin=$('#pin');pin.style.left=endX+'px';pin.style.top=endY+'px'
 pin.hidden=x<0||x>w||y<0||y>h
 populate()
}
function spinOff(){spin=false;$('#rotate').classList.remove('active')}
function setView(id,a,e){
 spinOff();az=a;elev=e
 document.querySelectorAll('#views button').forEach(b=>b.classList.toggle('active',b.id===id))
 renderTwin()
}
on('iso',()=>setView('iso',.86,.52));on('topView',()=>setView('topView',Math.PI,Math.PI/2));on('front',()=>setView('front',0,0))
function magnify(q){mag=Math.max(.6,Math.min(2.6,mag*q));renderTwin()}
on('zin',()=>magnify(1.18));on('zout',()=>magnify(1/1.18))
on('home',()=>{mag=1;setView('iso',.86,.52)})
on('coverage',()=>{showCoverage=!showCoverage;$('#coverage').classList.toggle('active',showCoverage);renderTwin()})
on('exploded',()=>{spread=1-spread;faces=buildVehicle(spread);$('#exploded').classList.toggle('active',!!spread);renderTwin()})
on('full',()=>document.body.classList.toggle('wide'))
let orbitFrame
on('rotate',()=>{
 if(spin)return spinOff()
 setView('iso',az,Math.min(elev,.95));spin=true;$('#rotate').classList.add('active')
 let old=performance.now()
 function turn(now){if(!spin)return;az+=(now-old)*.00032;old=now;renderTwin();orbitFrame=requestAnimationFrame(turn)}
 cancelAnimationFrame(orbitFrame);orbitFrame=requestAnimationFrame(turn)
})
let grab
viewer.onpointerdown=e=>{spinOff();viewer.setPointerCapture(e.pointerId);grab=[e.offsetX,e.offsetY,az,elev]}
viewer.onpointermove=e=>{
 if(!grab)return
 let x=e.offsetX-grab[0],y=e.offsetY-grab[1]
 if(Math.hypot(x,y)>3)setView('iso',grab[2]+x/120,Math.max(0,Math.min(Math.PI/2,grab[3]+y/150)))
}
viewer.onpointerup=e=>{
 if(grab&&Math.hypot(e.offsetX-grab[0],e.offsetY-grab[1])<=3){
   let id=hitMap[Math.floor(e.offsetY*ratio)*offscreen.width+Math.floor(e.offsetX*ratio)]
   if(id<8)selectPart(id)
 }
 grab=null
}
viewer.onpointercancel=()=>grab=null
viewer.onwheel=e=>{e.preventDefault();magnify(e.deltaY<0?1.09:1/1.09)}
viewer.onkeydown=e=>{
 if(!e.key.startsWith('Arrow'))return
 e.preventDefault();setView('iso',az+(e.key==='ArrowLeft'?-.15:e.key==='ArrowRight'?.15:0),Math.min(1.57,Math.max(0,elev+(e.key==='ArrowUp'?.12:e.key==='ArrowDown'?-.12:0))))
}
function go(page){
 document.body.classList.remove('engineering'); $('#engineering').classList.remove('active')
 spinOff();document.body.classList.remove('wide')
 document.body.classList.toggle('twinmode',page==='twin')
 $('#twin').classList.toggle('active',page==='twin')
 workspace(page==='tele'); $('#replay').classList.toggle('active',page==='replay')
}
for(let id of ['twin','tele','replay'])on(id,()=>go(id))
on('diagnose',()=>{
 if(part===5)return go('tele')
 if(part>5)return $('#system').click()
 const s=sensors()
 openPanel('Sensor diagnostics · '+clock(time),'<canvas id="radar" aria-label="Simulated planar scan"></canvas><table id=sensors><tr><th>Source</th><th>Simulation</th></tr>'+[['LiDAR',s.near+' nearest'],['Camera','Static sample'],['Ultrasonic',s.left+' / '+s.right],['ToF',s.tof],['IMU',yawRate(time).toFixed(2)+' rad/s']].map(([a,b],i)=>'<tr><td><button data-sensor="'+i+'">'+a+'</button></td><td>'+b+'</td></tr>').join('')+'</table><p>Forward is up. Each ring marks 1 m. Blue points show ray intersections with the lab model. Missing returns are unknown. Select a sensor to inspect its mount.</p>')
 document.querySelectorAll('[data-sensor]').forEach(b=>b.onclick=()=>{modal.close();selectPart(+b.dataset.sensor)})
 let el=$('#radar'),p=el.getContext('2d'),[w,h]=size(el,p)
 p.translate(w/2,h/2);p.strokeStyle='#34485c'
 for(let i=1;i<=5;i++){p.beginPath();p.arc(0,0,i*20,0,7);p.stroke()}
 p.fillStyle='#68f4cd';p.beginPath();p.moveTo(0,-9);p.lineTo(6,5);p.lineTo(-6,5);p.fill()
 p.fillStyle='#58c5ff';s.rays.forEach((v,i)=>{if(v<5.6)p.fillRect(Math.sin(i*Math.PI/90)*v*20-1,-Math.cos(i*Math.PI/90)*v*20-1,3,3)})
})
new ResizeObserver(renderTwin).observe(viewer)
selectPart(0);go('twin')
