'use strict'
// Display observations only. Never derive reported safety or sensor values from the model.
const instruments=(()=>{
 const get=id=>document.getElementById(id)
 const wheels=['FL','FR','RL','RR']
 const colors=['#60f2ce','#82bdff','#f4b869','#b79afb']
 const samples=[]
 const tabs=[...document.querySelectorAll('nav [data-page]')]
 for(const tab of tabs)tab.onclick=()=>{
   for(const other of tabs){
     get(other.dataset.page).hidden=other!==tab
     other.setAttribute('aria-pressed',String(other===tab))
   }
 }
 tabs[0].click()
 function tiles(id,items){
   get(id).replaceChildren(...items.map(([label,value,tone])=>{
     const box=document.createElement('div')
     const title=document.createElement('span'),v=document.createElement('b')
     title.textContent=label
     v.textContent=value??'—'
     if(tone)v.dataset.tone=tone
     box.append(title,v)
     return box
   }))
 }
 const canvas=get('vehicle')
 const model=buildVehicle(0)
 let az=.84
 function draw(){
   const ca=Math.cos(az),sa=Math.sin(az)
   const project=(x,y,z)=>{
     const d=x*ca-y*sa
     return [400+1.04*(x*sa+y*ca),175+1.04*(d*.52-(z-72)*.85),d*.85+(z-72)*.52]
   }
   const scene=raster(canvas.width,canvas.height,model,project,wheels.map(()=>[1,0]),-1)
   canvas.getContext('2d').putImageData(scene.pixels,0,0)
 }
 draw()
 let drag
 canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=[e.clientX,az]}
 canvas.onpointermove=e=>{if(drag){az=drag[1]+(e.clientX-drag[0])*.012;draw()}}
 canvas.onpointerup=canvas.onpointercancel=()=>{drag=null}
 canvas.onkeydown=e=>{
   if(['ArrowRight','ArrowLeft'].includes(e.key)){
     e.preventDefault()
     az+=e.key==='ArrowRight'?.18:-.18
     draw()
   }
 }
 function trace(){
   const channel=get('traceChannel').value
   const labels=['rpm','duty'].includes(channel)?wheels:['Requested','Reported']
   const ctx=get('motion').getContext('2d')
   ctx.clearRect(0,0,800,378)
   const rows=samples.map(s=>s[channel])
   const limit=Math.max(.01,...rows.flat().filter(Number.isFinite).map(Math.abs))*1.1
   ctx.font='17px monospace'
   ctx.textAlign='right'
   ctx.fillStyle='#9eb0c2'
   for(let i=-2;i<=2;i++){
     const y=188-i*74
     ctx.fillText(String(+(limit*i/2).toFixed(3)),98,y+6)
     ctx.fillStyle=i?'#24313e':'#425268'
     ctx.fillRect(114,y,662,1)
     ctx.fillStyle='#9eb0c2'
   }
   const legends=labels.map((label,j)=>{
     const tag=document.createElement('span')
     tag.style.color=colors[j]
     const latest=rows.at(-1)?.[j]
     tag.textContent=label+' '+(Number.isFinite(latest)?+latest.toFixed(3):'—')
     ctx.strokeStyle=ctx.fillStyle=colors[j]
     ctx.lineWidth=3
     let active=false
     ctx.beginPath()
     rows.forEach((row,i)=>{
       if(!Number.isFinite(row[j])){active=false;return}
       const x=775-(rows.length-1-i)*7.4,y=188-row[j]/limit*148
       if(active)ctx.lineTo(x,y)
       else ctx.moveTo(x,y)
       active=true
       ctx.fillRect(x-2,y-2,4,4)
     })
     ctx.stroke()
     return tag
   })
   get('traceKey').replaceChildren(...legends)
   if(!rows.flat().some(Number.isFinite)){
     ctx.textAlign='center';ctx.fillStyle='#b4c1d0';ctx.font='22px system-ui'
     ctx.fillText('No observations for this channel',440,166)
   }
 }
 get('traceChannel').onchange=trace
 let boot
 function observe(rows){
   const m=rows?.mcu?.data,s=rows?.supervisor?.data,w=rows?.wheels?.data
   if(m?.boot!=null&&m.boot!==boot){samples.length=0;boot=m.boot}
   const alarms=m?.fault_names?.join(' / ')??m?.faults
   tiles('summary',[
     ['MCU feedback',m?.inhibit??'UNKNOWN',m?.inhibit==='STOP'?'fault':''],
     ['Supervisor gate',s?.gate],['MCU faults',alarms,m?.faults&&m.faults!=='0x0'?'fault':''],
     ['Duty ceiling',m?.duty!=null?m.duty+' %':null],
     ['Watchdog',m?.watchdog!=null?m.watchdog+' ms':null],
     ['IMU receipt',rows?.imu?.state==='recent'&&rows.imu.receipt_hz!=null?rows.imu.receipt_hz+' Hz':null]
   ])
   get('wheelMode').textContent=w?.state??'No wheel feedback'
   tiles('tyres',wheels.map((label,i)=>[label,w?.rows[i][0]?.toFixed(2)]))
   tiles('proximity',['sonar_a','sonar_b','tof'].map((key,i)=>{
     const row=rows?.[key]
     return [['Sonar A','Sonar B','Time of flight'][i],row?.data?.distance_m?.toFixed(3)??row?.state??'offline']
   }))
   samples.push({speed:[s?.cmd_vx_mps,s?.actual_vx_mps],yaw_rate:[s?.cmd_wz_rad_s,s?.actual_wz_rad_s],
     rpm:wheels.map((_,i)=>w?.rows[i][0]),duty:wheels.map((_,i)=>w?.rows[i][2])})
   if(samples.length>90)samples.shift()
   trace()
 }
 return {observe,clear(){samples.length=0;boot=undefined}}
})()
