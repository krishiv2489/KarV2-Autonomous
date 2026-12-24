;(()=>{
 const root=$('#eng'),colors=['#58efd1','#71baff','#c399ff','#ffb856'],names=['FL','FR','RL','RR']
 const pages=['Motor sweep','Controller','Calibration','Fault checks']
 const storageKey='karv2.sandbox.v1',copy=v=>JSON.parse(JSON.stringify(v))
 let page=0,wheel=3,sample=7,enabled=[true,true,true,true],p=copy(bench.base),previous=null,profile='Handoff baseline',dirty=false
 let calibration=0,source=0,inputs=[[200,10],[1000,91],[942,180],[500,480],[0.3,10]]
 const sensors=['Left HC-SR04','Right HC-SR04','VL53L0X']
 const fmt=n=>Number(n).toFixed(1),n2=n=>Number(n).toFixed(2)
 function button(id,title,cls='mini'){return '<button id="'+id+'" class="'+cls+'">'+title+'</button>'}
 function heading(title,tag){return '<div class="row"><h2>'+title+'</h2><span class="tag">'+tag+'</span></div>'}
 function stats(values){return '<div class="stats">'+values.map(([label,value])=>'<div><small>'+label+'</small><b>'+value+'</b></div>').join('')+'</div>'}
 function table(values){return '<table>'+values.map(([label,value])=>'<tr><td>'+label+'</td><td>'+value+'</td></tr>').join('')+'</table>'}
 function pill(i){return '<i class="swatch" style="--ink:'+colors[i]+'"></i>'}
 function wheels(multi=false){
  return '<div class="wheelbar">'+names.map((name,i)=>'<button data-wheel="'+i+'" aria-pressed="'+(multi?enabled[i]:wheel===i)+'" class="'+(!multi&&wheel===i?'active':'')+'">'+pill(i)+name+'</button>').join('')+'</div>'
 }
 function plotBox(max,initial,label){
  return '<div id="curve"><canvas id="plot"></canvas><input type="range" id="cursor" min="0" max="'+max+'" value="'+initial+'" aria-label="'+label+'"></div>'
 }
 function plot(series,maximum,step,at,count,unit){
  const el=$('#plot');if(!el)return
  const ctx=el.getContext('2d'),[w,h]=size(el,ctx)
  const width=w-63,height=h-48,X=i=>34+i*width/count,Y=v=>h-30-v*height/maximum
  ctx.clearRect(0,0,w,h);ctx.font='12px monospace'
  for(let v=0;v<=maximum;v+=step){
   ctx.fillStyle='#2a3b4d';ctx.fillRect(33,Y(v),width,1)
   ctx.fillStyle='#9bafc3';ctx.textAlign='right';ctx.fillText(v,27,Y(v)+4)
  }
  const divs=page===0?10:8
  for(let i=0;i<=divs;i++){
   const x=X(i*count/divs);ctx.fillStyle='#213344';ctx.fillRect(x,18,1,height)
   if(w<480&&i%2)continue
   ctx.fillStyle='#a5b6c9';ctx.textAlign='center';ctx.fillText((page===0?i*10:i)+unit,x,h-7)
  }
  function dot(x,y,r,color){ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2);ctx.fill()}
  series.forEach(({values,color,dash})=>{
   ctx.setLineDash(dash?[5,5]:[]);ctx.strokeStyle=color;ctx.lineWidth=2
   ctx.beginPath();values.forEach((v,i)=>ctx.lineTo(X(i),Y(v)));ctx.stroke()
   if(page===0)values.forEach((v,i)=>dot(X(i),Y(v),3,color))
  })
  ctx.setLineDash([]);ctx.fillStyle='#adc9d795';ctx.fillRect(X(at),10,1,h-39)
  series.forEach(({values,color})=>{dot(X(at),Y(values[at]),6,'#0c141e');dot(X(at),Y(values[at]),4,color)})
  const cursor=$('#cursor');cursor.style.left='26px';cursor.style.width=(width+16)+'px'
 }
 function status(){$('#profileName').textContent=profile+(dirty?' · edited':'');$('#undo').disabled=!previous}
 function change(){dirty=true;status()}
 function replace(next,name){previous={p:copy(p),profile,dirty};p=copy(next);profile=name;dirty=false;screen()}
 function download(filename,text,type){
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([text],{type}));a.download=filename;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500)
 }
 function screen(){
  root.innerHTML='<div class="bar"><div><small class="eyebrow">ENGINEERING LAB</small><h1>Drive & calibration</h1></div><div class="actions"><span class="notice" id="profileName"></span>'+button('undo',icon('history')+'Undo','')+button('profiles','Profiles','')+button('saveProfile','Save profile','save')+'</div></div><div class="tabs">'+pages.map((name,i)=>'<button data-page="'+i+'" class="'+(page===i?'active':'')+'">'+name+'</button>').join('')+'</div><div id="work" class="work"></div>'
  status()
  on('undo',()=>{if(previous){({p,profile,dirty}=previous);previous=null;screen()}})
  on('profiles',showProfiles);on('saveProfile',saveProfile)
  root.querySelectorAll('[data-page]').forEach(b=>b.onclick=()=>{page=+b.dataset.page;screen()})
  ;[sweepPage,controllerPage,calibratePage,faultPage][page]()
  root.querySelectorAll('[data-wheel]').forEach(b=>b.onclick=()=>{
   const i=+b.dataset.wheel
   if(page===0){
    if(enabled[i]&&enabled.filter(Boolean).length===1)return
    enabled[i]=!enabled[i];b.setAttribute('aria-pressed',enabled[i]);sweepValues()
   }else{wheel=i;screen()}
  })
 }
 function sweepPage(){
  $('#work').innerHTML='<div class="col"><section>'+heading('Motor speed vs. PWM duty','Unloaded bench')+'<div id="summary"></div>'+plotBox(10,sample,'Duty sample index')+'<div class="row">'+wheels(true)+button('csv',icon('download')+'CSV')+'</div></section><section>'+heading('What the sweep tells us','1 s per point')+'<p>At 20% duty, the rear-right encoder recorded no pulses. All four wheels registered motion at 30%. At 100%, the front right led the rear right by 14.6 RPM.</p><p>These are lifted-wheel readings from the December 2026 handoff. They do not establish a continuous ground duty rating.</p></section></div><div class="col"><section><div id="reading"></div>'+button('tryDuty','Model this duty ceiling','mini full')+'</section><section class="fill">'+heading('Profile check','Estimate')+'<div id="quick"></div>'+button('review','Investigate limits','mini full')+'</section></div>'
  $('#cursor').oninput=e=>{sample=+e.target.value;sweepValues()}
  on('csv',()=>download('KarV2-unloaded-sweep.csv','duty_pct,FL_rpm,FR_rpm,RL_rpm,RR_rpm,reported_mean_rpm\n'+bench.sweep.map((r,i)=>[10*i,...r].join(',')).join('\n'),'text/csv'))
  on('tryDuty',()=>{previous={p:copy(p),profile,dirty};p.cap=sample*10;dirty=true;page=1;screen()})
  on('review',()=>{page=3;screen()})
  sweepValues()
 }
 function sweepValues(){
  const row=bench.sweep[sample],values=row.slice(0,4),max=Math.max(...values),min=Math.min(...values)
  $('#summary').innerHTML=stats([['Mean RPM',fmt(row[4])],['Spread · RPM',fmt(max-min)],['Ideal m/s',(row[4]*Math.PI*.07/60).toFixed(3)]])
  $('#reading').innerHTML=heading('Wheel comparison',sample*10+'% duty')+values.map((v,i)=>'<div class="wheelLine" style="--ink:'+colors[i]+'"><span>'+wheelNames[i]+'</span><div class="meter"><i style="width:'+v+'%"></i></div><b>'+fmt(v)+' RPM</b></div>').join('')+'<div class="muted">Bars use a 0–100 RPM scale. Select a point on the chart to compare all four wheels.</div>'
  const result=bench.issues(p,wheel)
  $('#quick').innerHTML=table([['Selected wheel',wheelNames[wheel]],['Duty ceiling',p.cap+'%'],['Target',n2(p.target)+' RPM'],['Sweep estimate',n2(result.max)+' RPM']])+'<div class="hint '+(result.over?'warn':'')+'">'+(result.over?'Target exceeds the interpolated speed by '+n2(p.target-result.max)+' RPM.':'Target falls within the interpolated bench range.')+'</div>'
  plot(colors.map((color,i)=>({color,values:bench.sweep.map(r=>r[i])})).filter((_,i)=>enabled[i]),100,20,sample,10,'%')
  $('#cursor').setAttribute('aria-valuetext',sample*10+'% duty')
 }
 const parameters=[
  ['target','Target speed · RPM',0,100,.01],['cap','Duty ceiling · %',0,100,1],
  ['kp','Proportional gain · Kp',0,5,.01],['ki','Integral gain · Ki',0,10,.01],['ff','Feed-forward · Kff',0,3,.01]
 ]
 function controllerPage(){
  $('#work').innerHTML='<div class="col"><section><div class="row"><h2>Step response</h2>'+wheels()+'</div><div id="summary"></div>'+plotBox(800,800,'Sample time in hundredths of a second')+'<div class="linekey"><span style="--ink:#58efd1">Speed · RPM</span><span style="--ink:#c2d3e3">Target · RPM</span><span style="--ink:#ffb856">Duty · %</span></div><div id="instant" class="hint"></div></section><section>'+heading('Model assumptions','Simulation only')+'<p>PI control with feed-forward, integral clamping and a 10 ms step. The motor model uses linear interpolation of the unloaded sweep and an assumed 280 ms time constant. It omits load, pulse timing, breakaway compensation and firmware fault logic.</p></section></div><div class="col"><section>'+heading('Control parameters','Sandbox')+parameters.map(([key,label,min,max,step])=>{
   const bounds=' min="'+min+'" max="'+max+'" step="'+step+'" value="'+p[key]+'" aria-label="'+label+'"'
   return '<label class="field"><div><span>'+label+'</span><input type="range" id="r'+key+'"'+bounds+'></div><input type="number" required id="n'+key+'"'+bounds+'></label>'
  }).join('')+'<div class="muted">Ranges apply only to the numerical model. Settings stay in this browser.</div>'+button('resetPI','Restore handoff gains and limits','mini full')+'</section><section class="fill"><h2>Tracking check</h2><div id="check"></div>'+button('fault','View fault checks','mini full')+'</section></div>'
  parameters.forEach(([key])=>{
   const slider=$('#r'+key),field=$('#n'+key)
   for(let input of [slider,field]){
    input.onfocus=()=>{input.dataset.firstEdit='true'}
    input.oninput=()=>{if(input.validity.valid){
      if(input.dataset.firstEdit!=='false'){previous={p:copy(p),profile,dirty};input.dataset.firstEdit='false'}
      p[key]=+input.value;(input===field?slider:field).value=input.value;change();stepValues()}}
    input.onblur=()=>input.value=p[key]
   }
  })
  $('#cursor').oninput=stepValues
  on('resetPI',()=>{previous={p:copy(p),profile,dirty};parameters.forEach(([k])=>p[k]=bench.base[k]);dirty=true;screen()})
  on('fault',()=>{page=3;screen()});stepValues()
 }
 function stepValues(){
  const r=bench.simulate(p,wheel),i=+$('#cursor').value,point=r.response[i]
  $('#summary').innerHTML=stats([['Final RPM',n2(r.rpm)],['Peak RPM',n2(r.peak)],['Limited time',fmt(r.limited)+'%']])
  $('#instant').textContent=n2(i/100)+' s · '+n2(point[0])+' RPM · '+fmt(point[1])+'% applied duty'
  $('#check').innerHTML='<div class="hint '+(r.limited>0?'warn':'')+'">Target minus final speed is '+n2(p.target-r.rpm)+' RPM. '+(r.limited?'Requested duty exceeded '+p.cap+'% for '+n2(r.limited*.08)+' s.':'No duty clipping in this run.')+'</div>'
  plot([0,1,2].map((j)=>({color:['#58efd1','#ffb856','#c2d3e3'][j],dash:j===2,values:r.response.map(a=>a[j])})),100,20,i,800,'s')
 }
 const methods=[
  ['Encoder','Pulse count','Wheel revolutions','pulses/rev','Divide total pulses by verified full revolutions.'],
  ['Diameter','Distance travelled · mm','Pulse count','mm','Use a straight run and an independent distance measurement.'],
  ['Skid track','Right minus left travel · mm','External yaw change · degrees','mm','Use signed wheel travel and an independently measured turn angle.'],
  ['Range','Reference distance · mm','Sensor reading · mm','mm','The correction is added to future readings. A single point corrects bias only.'],
  ['Gyroscope','Accumulated yaw drift · degrees','Still duration · s','°/s','Keep the IMU stationary. Subtract this estimated bias from the raw yaw rate.']
 ]
 function calibratePage(){
  const [label,a,b,unit,note]=methods[calibration]
  $('#work').innerHTML='<div class="col"><section>'+heading('Calibration calculator','Offline')+'<div class="tabs">'+methods.map(([name],i)=>'<button class="'+(calibration===i?'active':'')+'" data-method="'+i+'">'+name+'</button>').join('')+'</div>'+
  (calibration<2?wheels():calibration===3?'<div class="wheelbar">'+sensors.map((n,i)=>'<button data-source="'+i+'" class="'+(source===i?'active':'')+'">'+n+'</button>').join('')+'</div>':'')+
  '<p>'+note+'</p><div class="hint">Inputs start with examples. Replace them with your measurements before saving a calibration.</div>'+
  [a,b].map((name,i)=>'<label class="field">'+name+'<input id="measure'+i+'" type="number" step="any" required value="'+inputs[calibration][i]+'"></label>').join('')+
  '<div class="rule"></div><span class="muted">Calculated '+label.toLowerCase()+'</span><div id="answer" class="result"></div>'+button('applyCalc','Use in draft profile','mini full')+'<p id="calstatus" role="status"></p></section></div><div class="col"><section>'+heading('Draft calibration','Browser only')+'<div id="caldata"></div></section><section><h2>Scope</h2><p>Draft geometry and encoder settings feed the fault checks. Sensor corrections are stored for export. Lab edits leave recorded samples, replay and the digital twin unchanged.</p></section></div>'
  root.querySelectorAll('[data-method]').forEach(b=>b.onclick=()=>{calibration=+b.dataset.method;screen()})
  root.querySelectorAll('[data-source]').forEach(b=>b.onclick=()=>{source=+b.dataset.source;screen()})
  function update(){
   let [x,y]=[0,1].map(i=>$('#measure'+i).valueAsNumber)
   if(Number.isFinite(x)&&Number.isFinite(y))inputs[calibration]=[x,y]
   const answer=[x/y,x*p.ppr[wheel]/(Math.PI*y),x*180/(Math.PI*y),x-y,x/y][calibration]
   const valid=Number.isFinite(answer)&&Math.abs(answer)<1e6&&[
    x>0&&Number.isInteger(x)&&y>0&&Number.isInteger(y),x>0&&y>0&&Number.isInteger(y),
    answer>0&&y!==0,x>0&&y>0,y>0
   ][calibration]&&(calibration>=3||answer>=.001)
   $('#answer').textContent=valid?answer.toFixed(3)+' '+unit:'Check input values and signs'
   $('#calstatus').textContent=''
   $('#applyCalc').disabled=!valid
   on('applyCalc',()=>{
    if(!valid)return
    previous={p:copy(p),profile,dirty}
    const v=+answer.toFixed(3)
    if(calibration===0)p.ppr[wheel]=v
    if(calibration===1)p.diameter=v
    if(calibration===2)p.track=v
    if(calibration===3)p.offset[source]=v
    if(calibration===4)p.yawBias=v
    change();update();$('#calstatus').textContent='Updated the draft. Select Save profile to keep a copy.'
   })
   $('#caldata').innerHTML=table([['Diameter',p.diameter+' mm'],['Track',p.track+' mm'],...names.map((n,i)=>[n+' encoder',p.ppr[i]+' PPR']),...sensors.map((n,i)=>[n,p.offset[i]+' mm']),['Gyro bias',p.yawBias+' °/s']])
  }
  $('#measure0').oninput=$('#measure1').oninput=update;update()
 }
 function faultPage(){
  const r=bench.issues(p,wheel),dt=r.low<1e-6?'No rotation':fmt(r.pulse)+' ms'
  $('#work').innerHTML='<div class="col"><section><div class="row"><h2>Speed feasibility</h2>'+wheels()+'</div>'+
   stats([['Target RPM',n2(p.target)],['Estimate',n2(r.max)],['Ceiling',p.cap+'%']])+
   '<div class="hint '+(r.over?'warn':'')+'">'+(r.over?'Possible saturation. The requested speed exceeds the bench estimate. Compare requested and applied duty and check battery voltage under load.':'Within the estimated unloaded range. Ground performance still needs measurement.')+'</div>'+button('tune','Test in controller','mini full')+'</section><section>'+heading('Inside wheel pulse timing','Historical turn')+
   table([['Linear and yaw speed','0.12 m/s · 0.70 rad/s'],['Inside speed magnitude',r.low.toFixed(4)+' m/s'],['Expected edge interval',dt],['Historical stall timeout','600 ms']])+
   '<div class="hint '+(r.slow?'warn':'')+'">'+(r.slow?'One valid pulse interval exceeds the timeout. Check the actual stall logic with a delayed-edge regression test.':r.low<1e-6?'A stationary wheel should not be expected to emit pulses.':'The nominal interval is within the historical timeout. Allow for uncertainty and slip.')+'</div><p>This is a hypothetical inside-wheel check using the selected encoder calibration. It does not diagnose the event-day stop.</p></section></div><div class="col"><section>'+heading('Diagnostic checklist','Offline')+
   '<p>Use the replay and historical evidence to investigate. No fault flags are read from the rover.</p>'+[
    ['Rover curves right','Compare left and right speeds at equal targets. Check wheel direction, drag, grip and applied duty.'],
    ['Arming rejected','The handoff recorded UNKNOWN cutoff feedback. Verify the independent switch feedback circuit. The enable output cannot confirm power isolation.'],
    ['Sudden stop','Compare the first fault timestamp with encoder progress, command expiry, boot ID and supply voltage.'],
    ['Pi shuts down','Correlate power and undervoltage logs with camera and scan startup. Confirm supply stability under the combined load.']
   ].map(([a,b])=>'<details><summary>'+a+'</summary><p>'+b+'</p></details>').join('')+button('demoStop','Inspect simulated sign stop','mini full')+'</section></div>'
  on('tune',()=>{page=1;screen()});on('demoStop',()=>{if(recording){window.open('index.html#sample-stop','_blank','noopener');return}go('replay');$('#incident').click()})
 }
 function saved(){return JSON.parse(localStorage.getItem(storageKey)||'[]')}
 function saveProfile(){
  openPanel('Save lab profile','<label>Profile name<input id="eName" class="einput" maxlength="40" placeholder="Indoor test"></label><p class="einfo">Each save creates a new snapshot in this browser. Nothing is sent to the rover.</p><p id="saveNote" role="status"></p>'+button('confirmProfile','Save snapshot','ebtn primary'))
  $('#eName').focus()
  on('confirmProfile',()=>{
   let name=$('#eName').value.trim()
   if(!name){$('#saveNote').textContent='Enter a name.';return}
   try{const records=saved();records.unshift({name,date:new Date().toISOString(),params:p});localStorage.setItem(storageKey,JSON.stringify(records))}
   catch{$('#saveNote').textContent='Storage unavailable. Export the draft from Profiles instead.';return}
   profile=name;dirty=false;status();modal.close()
  })
 }
 function showProfiles(){
  openPanel('Lab profiles','<p class="einfo">Load a snapshot to compare settings. Undo restores the previous draft. Exports contain simulation parameters only.</p><div id="historyList"></div><br>'+button('json','Export current draft · JSON','ebtn'))
  let records=[]
  try{records=saved()}catch{}
  ;[{name:'Handoff baseline',params:bench.base},...records].forEach(item=>{
   const row=document.createElement('div');row.className='edialog'
   const text=document.createElement('span');text.textContent=item.name
   const sub=document.createElement('small');sub.textContent=(item.date?new Date(item.date).toLocaleString()+' · ':'')+item.params.cap+'% · '+item.params.target+' RPM'
   text.append(sub);row.append(text)
   const load=document.createElement('button');load.className='ebtn';load.textContent='Load';load.onclick=()=>{replace(item.params,item.name);modal.close()}
   row.append(load);$('#historyList').append(row)
  })
  on('json',()=>download('KarV2-lab-profile.json',JSON.stringify({version:1,scope:'offline-simulation-only',profile,dirty,units:{diameter:'mm',track:'mm',ppr:'pulses/rev [FL,FR,RL,RR]',target:'RPM',cap:'%',offset:'mm [left HC-SR04,right HC-SR04,VL53L0X]',yawBias:'degrees/s'},parameters:p},null,2),'application/json'))
 }
 on('engineering',()=>{
  pause();spinOff();document.body.classList.remove('wide','twinmode','labmode')
  document.body.classList.add('engineering')
  document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('active',b.id==='engineering'))
  screen()
 })

 window.addEventListener('resize',()=>{if(document.body.classList.contains('engineering')){if(page===0)sweepValues();if(page===1)stepValues()}})
 $('#engineering').click()
})()
