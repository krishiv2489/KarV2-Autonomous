'use strict'
const el=id=>document.getElementById(id)
const labels={tf:'Dynamic TF · latest batch',static_tf:'Static TF · latest batch',speed_limit:'Speed limit event',sonar_a:'Sonar A',sonar_b:'Sonar B',tof:'Time of flight',raw_range:'MCU range · latest',
 demand:'Wheel command · observed',diagnostics:'Diagnostics',joints:'Wheel joints',inertial:'Processed IMU',
 manual:'Manual input',nav:'Navigation input',smoothed:'Smoothed input',safe:'Safe velocity topic',localization:'AMCL pose',mcu:'Motor controller',mission:'Mission',imu:'IMU',odom:'Wheel odometry',filtered:'Filtered odometry',stop:'Stop sign'}
const local=['localhost','127.0.0.1'].includes(location.hostname)
let sample=false, generation=0, snapshot=null, cached=null, previous={}
for(const [id,label] of Object.entries(labels)){
 const section=document.createElement('section')
 section.id='signal-'+id
 section.innerHTML='<div class="bar"><h2>'+label+'</h2><span id="'+id+'State"></span></div><div id="'+id+'"></div>'
 el('metrics').append(section)
}
const fmt=v=>v==null?'—':typeof v==='number'?String(+v.toFixed(3)):Array.isArray(v)?v.map(fmt).join(' / '):String(v)
function log(text){
 el('log').textContent=[new Date().toLocaleTimeString()+'   '+text,...el('log').textContent.split('\n')].slice(0,60).join('\n')
}
el('clear').onclick=()=>el('log').textContent=''
const units={rpm:'RPM',duty:'%',temperature:'°C',accel:'m/s²',gyro:'rad/s',speed:'m/s',yaw_rate:'rad/s',x:'m',y:'m',watchdog:'ms'}
function fields(key,data){
 const box=el(key)
 box.replaceChildren()
 for(const [name,value] of Object.entries(data||{source:'No current data'})){
  const row=document.createElement('dl'),dt=document.createElement('dt'),dd=document.createElement('dd')
  dt.textContent=name.replaceAll('_',' ')
  dd.textContent=fmt(value)+(units[name]?' '+units[name]:'')
  row.append(dt,dd);box.append(row)
 }
}
function plot(id,data){
 const c=el(id).getContext('2d')
 c.clearRect(0,0,760,400)
 c.fillStyle='#8ca2bb';c.font='20px monospace';c.textAlign='center'
 const note=el(id+'Note')
 if(!data){
  c.fillText('No '+id+' data',380,206)
  note.textContent=id==='map'?'Waiting for /map':'Waiting for /scan'
  return
 }
 if(id==='scan'){
  c.strokeStyle='#24394d'
  for(let r=1;r<=6;r++){
   c.beginPath();c.arc(380,200,31*r,0,Math.PI*2);c.stroke()
  }
  c.fillStyle='#ffb55e';c.beginPath();c.moveTo(380,186);c.lineTo(372,209);c.lineTo(388,209);c.fill()
  c.fillStyle='#60efd1'
  for(const [x,y] of data.points)c.fillRect(378-31*y,198-31*x,4,4)
  note.textContent=data.frame+' · '+data.count+' valid returns · 1 m rings · +X up'
 }else{
  const w=data.cells[0].length,h=data.cells.length,k=Math.min(760/w,400/h)
  data.cells.forEach((row,y)=>row.forEach((v,x)=>{
   c.fillStyle=v<0?'#182536':v>=50?'#9af5e3':'#345064'
   c.fillRect((760-k*w)/2+x*k,(400-k*h)/2+(h-1-y)*k,Math.ceil(k),Math.ceil(k))
  }))
  note.textContent=data.frame+' · '+data.width+' × '+data.height+' · '+fmt(data.resolution)+' m/cell · grid axes'
 }
}
function showCamera(data){
 const canvas=el('camera')
 canvas.hidden=!data
 el('cameraNote').textContent=data?data.width+' × '+data.height+' · '+data.encoding+' · /camera/image_raw':'No frame · Start the local monitor with --camera for RGB8, BGR8 or mono8.'
 if(!data){canvas.width=1;return}
 canvas.width=data.width;canvas.height=data.height
 const c=canvas.getContext('2d'),frame=c.createImageData(data.width,data.height)
 const raw=atob(data.pixels),mono=data.encoding==='mono8',bgr=data.encoding==='bgr8'
 for(let i=0,j=0;i<raw.length;i+=mono?1:3,j+=4){
  frame.data[j]=raw.charCodeAt(i+(bgr?2:0))
  frame.data[j+1]=raw.charCodeAt(i+(mono?0:1))
  frame.data[j+2]=raw.charCodeAt(i+(mono||bgr?0:2))
  frame.data[j+3]=255
 }
 c.putImageData(frame,0,0)
}
// Preserve states and ages only. Images, coordinates and scans stay out of history.
const historyKeys=['scan','map','camera','wheels','supervisor',...Object.keys(labels)]
const recentPolls=[]
const lanes=new Map()
for(const key of historyKeys){
 const label=document.createElement('label')
 const text=document.createElement('span')
 text.textContent=labels[key]||key
 const bar=document.createElement('div')
 label.append(text,bar);el('lanes').append(label)
 lanes.set(key,bar)
}
function updateHistory(rows){
 const entry={time:new Date().toISOString(),streams:{}}
 let fresh=0,missing=0
 for(const key of historyKeys){
  const row=rows?.[key]
  const state=sample?row?'sample':'absent':row?.state||'offline'
  entry.streams[key]={state,age_s:row?.age??null}
  if(state==='recent')fresh++
  if(['stale','invalid'].includes(state))missing++
  const bar=lanes.get(key),cell=document.createElement('i')
  cell.dataset.state=state
  cell.title=entry.time+' · '+state+(row?.age!=null?' · '+fmt(row.age)+' s':'')
  bar.append(cell)
  if(bar.children.length>90)bar.firstChild.remove()
 }
 recentPolls.push(entry)
 if(recentPolls.length>90)recentPolls.shift()
 el('saveHealth').disabled=false
 el('window').textContent=sample?'Static example':recentPolls.length+' / 90 polls'
 el('healthSummary').textContent=sample?'Blue shows sample data. Camera imagery is absent.':fresh+' recent · '+missing+' stale or invalid · '+(historyKeys.length-fresh-missing)+' cached, waiting or offline'
}
el('saveHealth').onclick=()=>{
 const payload={source:sample?'sample':'bridge polling',observations:recentPolls}
 const a=document.createElement('a')
 a.href=URL.createObjectURL(new Blob([JSON.stringify(payload,null,2)],{type:'application/json'}))
 a.download='KarV2-stream-history.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)
}
let lastMap
function render(rows,status){
 snapshot=rows
 instruments.observe(rows)
 updateHistory(rows)
 el('save').disabled=!rows
 el('connection').textContent=status
 el('connection').dataset.state=sample?'sample':rows?'recent':'offline'
 for(const key of ['scan','map','camera','wheels','supervisor',...Object.keys(labels)]){
  const row=rows?.[key],state=row?.state||(sample?'absent':'offline'),data=row?.data
  const tag=el(key+'State')
  tag.textContent=state+(row?.age!=null?' · '+row.age.toFixed(1)+' s':'')
  tag.dataset.state=state
  tag.title=row?.topic||''
  if(row?.receipt_hz!=null)tag.textContent+=' · '+row.receipt_hz+' Hz'
  const detail=key==='supervisor'&&data?' · '+data.gate+' · '+data.faults+' · armed '+data.armed:key==='mcu'&&data?' · faults '+data.faults:''
  if(previous[key]!==state+detail){log(key+' · '+state+detail);previous[key]=state+detail}
  if(key==='camera')showCamera(data)
  else if(key==='map'){
   if(lastMap!==data||!data)plot(key,data)
   lastMap=data
  }else if(key==='scan')plot(key,data)
  else if(key==='wheels'){
   el('rows').replaceChildren()
   ;['FL','FR','RL','RR'].forEach((wheel,i)=>{
    const tr=document.createElement('tr')
    for(const val of [wheel,...(data?.rows[i]||Array(5).fill(null)),data?.pulse_hz?.[i],data?.requested_duty_pct?.[i]]){
     const td=document.createElement('td');td.textContent=fmt(val);tr.append(td)
    }
    el('rows').append(tr)
   })
   el('driveNote').textContent=data?[data.state,'FL / FR / RL / RR','Command age '+fmt(data.cmd_age_ms)+' ms','Sequence '+fmt(data.sample_seq),'Encoder valid '+fmt(data.encoder_valid),'RPM valid '+fmt(data.rpm_valid)].join(' · '):'Wheel feedback unavailable'
  }else fields(key,data)
 }
}
el('filter').oninput=()=>{
 for(const [key,name] of Object.entries(labels)){
  el('signal-'+key).hidden=!(name+' '+(snapshot?.[key]?.topic||'')).toLowerCase().includes(el('filter').value.trim().toLowerCase())
 }
}
function fixture(){
 const points=Array.from({length:480},(_,i)=>{
  const t=i*Math.PI/240,r=Math.min(4/Math.abs(Math.cos(t)),6/Math.abs(Math.sin(t)),i>57&&i<94?2:9)
  return [r*Math.cos(t),r*Math.sin(t)]
 })
 const cells=Array.from({length:80},(_,y)=>Array.from({length:120},(_,x)=>
  x<4||x>115||y<4||y>75?-1:x===4||x===115||y===4||y===75||x===42&&y<54||x>70&&x<86&&y>38&&y<56?100:0))
 const data={sonar_a:{distance_m:.61},sonar_b:{distance_m:.72},tof:{distance_m:.53},scan:{frame:'sample_laser',count:480,points},map:{frame:'sample_map',cells,width:120,height:80,resolution:.1},
 wheels:{state:'SIMULATED',rows:Array.from({length:4},(_,i)=>[0,0,0,100+i,'ZERO'])},
 supervisor:{gate:'SIM_NO_ACTUATION',armed:false,inhibit:'UNKNOWN',faults:'0x0'},
 mcu:{faults:'0x0',boot:'sample'},imu:{accel:[0,0,9.81],gyro:[0,0,0]},mission:{state:'WAIT_FOR_ARM',approved:false},
 odom:{frame:'sample_odom',x:0,y:0,speed:0},filtered:{frame:'sample_odom',x:0,y:0,speed:0},stop:{confirmed:false}}
 return Object.fromEntries(Object.entries(data).map(([k,v])=>[k,{data:v,state:'sample'}]))
}
let credential=''
async function read(path){
 const url=local?path:'http://127.0.0.1:8765'+path
 const res=await fetch(url,{cache:'no-store',credentials:'omit',redirect:'error',referrerPolicy:'no-referrer',
  headers:credential?{Authorization:'Bearer '+credential}:{},signal:AbortSignal.timeout(1500)})
 if(!res.ok)throw Error()
 return res.json()
}
async function poll(token){
 if(token!==generation)return
 try{
  const rows=await read('/api/status')
  if(token!==generation)return
  if(rows.map.state==='cached'){
   if(cached?.seq!==rows.map.seq){
    const map=await read('/api/map')
    if(token!==generation)return
    cached=map
   }
   rows.map={...cached,age:rows.map.age}
  }else cached=null
  if(!rows.mcu?.state||!rows.wheels?.state)throw Error('Unexpected bridge response')
  render(rows,'ROS bridge · read only')
  el('setup').open=false
 }catch{
  if(token===generation){
   cached=null
   render(null,'Bridge unavailable · check tunnel, token and local network access')
   if(credential){
    credential=''
    el('disconnect').hidden=true
    el('demo').disabled=false
    el('pair').hidden=false
    el('setup').open=true
    return
   }
  }
 }
 if(token===generation)setTimeout(()=>poll(token),350)
}
function start(){
 generation++;cached=null
 instruments.clear()
 el('pair').hidden=local||!!credential||sample
 el('disconnect').hidden=!credential
 el('demo').disabled=!!credential
 el('filter').value=''
 el('filter').oninput()
 recentPolls.length=0
 for(const bar of lanes.values())bar.replaceChildren()
 previous={}
 el('log').textContent=''
 el('demo').textContent=sample?'Exit sample':'Preview sample'
 if(sample)return render(fixture(),'Sample · offline')
 render(null,local||credential?'Connecting…':'Local bridge required')
 if(local||credential)poll(generation)
}
el('pair').onsubmit=e=>{
 e.preventDefault()
 const value=el('secret').value.trim()
 el('secret').value=''
 if(!/^[A-Za-z0-9_-]{43}$/.test(value)){
  el('connection').textContent='Expected the 43-character bridge token'
  return
 }
 credential=value
 sample=false
 start()
}
el('disconnect').onclick=()=>{credential='';start();el('setup').open=true}
el('demo').onclick=()=>{sample=!sample;el('secret').value='';el('setup').open=!sample&&!local;start()}
el('save').onclick=()=>{
 if(!snapshot)return
 const a=document.createElement('a')
 a.href=URL.createObjectURL(new Blob([JSON.stringify({source:sample?'sample':'ROS',saved:new Date().toISOString(),snapshot},(key,value)=>key==='pixels'?undefined:value)],{type:'application/json'}))
 a.download=sample?'sample.json':'ros-snapshot.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500)
}
el('setup').open=!local
start()
