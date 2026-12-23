// Read-only replay tools. Never connect the simulated scene to the ROS bridge.
;(() => {
  const name = () => $('#map h1').textContent
  const sample = t => {
    if (recording) return recording.sample(t)
    const [x,y] = pos(progress(t))
    return {x,y,d:total*progress(t),v:velocity(t)}
  }
  const boxes = () => recording?.objects || obstacles
  const seconds = t => clock(t) + '.' + Math.floor(t*10%10)
  const button = (text,handler) => {
    const el=document.createElement('button')
    el.textContent=text
    el.onclick=handler
    return el
  }
  let source, notes=[], key, stored=true, previous=-1
  const fields = [['Distance','m','route'],['Heading','°','focus'],['Nearest object','m','layers'],['Turn rate','rad/s','pulse']]
  $('#readouts').innerHTML=fields.map(([label,unit,symbol])=>
    '<div><small>'+icon(symbol)+label+'</small><b></b> <span>'+unit+'</span></div>').join('')
  const values=[...document.querySelectorAll('#readouts b')]
  function loadRun(){
    source=recording
    intervalA=intervalB=null
    previous=-1
    // Keep plans with identical names but different geometry or timing separate.
    const identity=JSON.stringify([name(),events,recording?.line,recording?.objects,duration])
    let hash=2166136261
    for(const ch of identity)hash=Math.imul(hash^ch.charCodeAt(0),16777619)
    key='karv2.notes.1.'+(hash>>>0)
    notes=[];stored=true
    try{
      notes=JSON.parse(localStorage.getItem(key)||'[]').filter(n=>n&&typeof n.text==='string'&&Number.isFinite(n.t)&&n.t>=0&&n.t<=duration).slice(0,100)
    }catch{stored=false}
    drawMarkers()
  }
  function saveNotes(){
    try{localStorage.setItem(key,JSON.stringify(notes));stored=true}catch{stored=false}
    drawMarkers()
  }
  function drawMarkers(){
    const layer=$('#markers')
    layer.replaceChildren()
    const add=(t,title,style,fn)=>{
      const b=button('',fn)
      b.title=seconds(t)+' · '+title
      b.setAttribute('aria-label',b.title)
      b.className=style
      b.style.left=100*t/duration+'%'
      layer.append(b)
    }
    events.forEach(([t,title],i)=>add(t,title,!recording&&i===2?'warning':'event',()=>jump(t)))
    notes.forEach(n=>add(n.t,n.text,'note',()=>jump(n.t)))
    if(intervalA!==null){
      const band=document.createElement('div')
      band.style.left=100*intervalA/duration+'%'
      band.style.width=100*((intervalB??duration)-intervalA)/duration+'%'
      layer.append(band)
    }
    $('#segment').textContent=intervalB!==null?'A–B':intervalA!==null?'Set B':'Set A'
    $('#segment').classList.toggle('selected',intervalA!==null)
    $('#clearSegment').hidden=intervalA===null
    $('#segment').title=intervalA===null?'Set start (I)':intervalB===null?'Start '+seconds(intervalA)+' · Set end (O)':seconds(intervalA)+' – '+seconds(intervalB)+' · Replay interval'
  }
  window.updateStudio=()=>{
    if(source!==recording) loadRun()
    if(document.body.matches('.twinmode,.labmode'))return
    const p=sample(time)
    const heading=(recording?p.heading:pos(progress(time))[2])*180/Math.PI
    const numbers=[p.d.toFixed(2),((-heading+3600)%360).toFixed(1),RunAnalysis.nearest(p.x,p.y,boxes()).toFixed(2),yawRate(time).toFixed(2)]
    values.forEach((v,i)=>{if(v.textContent!==numbers[i])v.textContent=numbers[i]})
    const current=events.findLastIndex(e=>e[0]<=time)
    if(previous!==current){
      previous=current
      const el=logs[current],list=$('#logs')
      if(el) list.scrollTop=el.offsetTop-list.offsetTop-(list.clientHeight-el.offsetHeight)/2
    }
  }
  on('track',()=>{
    follow=!follow
    $('#track').setAttribute('aria-pressed',follow)
    zoom=follow?2:1;dx=dy=0;draw()
  })
  function reset(){intervalA=intervalB=null;drawMarkers()}
  function begin(){
    if(time>=duration)return openPanel('End of replay','Choose an earlier start time.')
    intervalA=time;intervalB=null;drawMarkers()
  }
  function end(){
    if(intervalA===null||time<=intervalA)return openPanel('Choose a later end','Set A first, then move the playhead past A and set B.')
    intervalB=time;drawMarkers();jump(intervalA);$('#play').click()
  }
  on('segment',()=>intervalB!==null?(jump(intervalA),$('#play').click()):intervalA===null?begin():end())
  on('clearSegment',reset)
  const probe=$('#probe')
  $('#seek').addEventListener('pointermove',e=>{
    const r=e.target.getBoundingClientRect()
    const f=Math.min(1,Math.max(0,(e.clientX-r.left)/r.width))
    probe.hidden=false
    probe.textContent=seconds(f*duration)+' · '+velocity(f*duration).toFixed(3)+' m/s'
    probe.style.left=Math.min(r.width-82,Math.max(82,f*r.width))+'px'
  })
  for(const event of ['pointerleave','pointercancel','pointerup'])$('#seek').addEventListener(event,()=>probe.hidden=true)
  function notebook(){
    openPanel('Replay notes','<form id=entry><label for=observation></label><input id=observation placeholder="What did you observe?" maxlength=180 required autocomplete=off><button>Save note</button></form><p id=storage></p><div id=entries></div>')
    $('#entry label').textContent=seconds(time)
    $('#storage').textContent=stored?'Saved in this browser for this run.':'Browser storage unavailable. Export the report to keep notes.'
    $('#entry').onsubmit=e=>{
      e.preventDefault()
      const text=$('#observation').value.trim()
      if(!text||notes.length>=100)return
      notes.push({t:time,text});notes.sort((a,b)=>a.t-b.t)
      saveNotes()
      if(stored)modal.close()
      else notebook()
    }
    if(notes.length>=100)$('#entry').textContent='100 notes saved. Remove a note to add another.'
    else $('#observation').focus()
    notes.forEach((n,i)=>{
      const row=document.createElement('div')
      row.append(button(seconds(n.t)+'   '+n.text,()=>{modal.close();jump(n.t)}),
        button('Delete',()=>{notes.splice(i,1);saveNotes();notebook()}))
      $('#entries').append(row)
    })
  }
  on('mark',notebook)
  function report(){
    const clipped=intervalB!==null
    const a=clipped?intervalA:0,b=clipped?intervalB:duration
    const {times,distances,...r}=RunAnalysis.summarize(sample,boxes(),a,b)
    const rows=[['Travel',r.travel_m,'m'],['Peak speed',r.peak_m_s,'m/s'],['Zero linear speed',r.stationary_s,'s'],['Closest centre distance',r.nearest_centre_m,'m']]
    openPanel(clipped?'Interval analysis':'Run analysis',
      '<small>SIMULATION · '+seconds(a)+' – '+seconds(b)+'</small><div class=runStats>'+
      rows.map(([label,value,unit])=>'<div><small>'+label+'</small><b>'+value.toFixed(3)+' '+unit+'</b></div>').join('')+
      '</div><b>Distance to nearest object</b><canvas id=profilePlot aria-label="Distance from rover centre to nearest model surface over time"></canvas>'+
      '<p>Sampled every '+r.step_s.toFixed(3)+' s from the simulated centre to walls and equipment. This excludes the rover footprint and cannot establish safe clearance.</p>'+
      '<div class=runActions><button id=closest>Inspect '+seconds(r.closest_s)+'</button><button id=around>Loop encounter</button><button id=downloadReport>Export JSON</button></div>')
    const chart=$('#profilePlot'),ctx=chart.getContext('2d'),[w,h]=size(chart,ctx)
    const peak=Math.max(.01,...distances)
    const x=t=>8+(t-a)/(b-a)*(w-16)
    const y=d=>h-18-(h-36)*d/peak
    ctx.beginPath()
    distances.forEach((d,i)=>ctx.lineTo(x(times[i]),y(d)))
    ctx.strokeStyle='#56e6ce';ctx.lineWidth=2;ctx.stroke()
    ctx.lineTo(w-8,h);ctx.lineTo(8,h);ctx.fillStyle='#56e6ce14';ctx.fill()
    ctx.fillStyle='#ffc46a';ctx.beginPath();ctx.arc(x(r.closest_s),y(r.nearest_centre_m),5,0,7);ctx.fill()
    chart.onclick=e=>{modal.close();jump(a+(b-a)*Math.max(0,Math.min(1,(e.offsetX-8)/(w-16))))}
    on('closest',()=>{modal.close();jump(r.closest_s)})
    on('around',()=>{
      modal.close();intervalA=Math.max(a,r.closest_s-4);intervalB=Math.min(b,r.closest_s+4)
      drawMarkers();jump(intervalA);$('#play').click()
    })
    on('downloadReport',()=>{
      const data={scope:'offline simulation, centre distance only',name:name(),...r,
        notes:notes.filter(n=>n.t>=a&&n.t<=b),events:events.filter(([t])=>t>=a&&t<=b)}
      const link=document.createElement('a')
      link.download='KarV2-review.json'
      link.href=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}))
      link.click();setTimeout(()=>URL.revokeObjectURL(link.href),1000)
    })
  }
  on('report',report)
  function commands(){
    if(document.body.matches('.planning'))$('#startPlan').dispatchEvent(new Event('pauseplan'))
    openPanel('Find a tool','<input id=searchTools type=search aria-label="Search tools" placeholder="Search views, tools or events"><div id=results></div>')
    const items=['replay','missions','tele','twin','engineering','system'].map(id=>[$('#'+id).getAttribute('aria-label'),()=>$('#'+id).click()])
    items.push(['ROS 2 · read-only monitor',()=>location.href='monitor.html'],
      ['Run analysis',()=>{$('#replay').click();report()}],
      ['Replay notes · B',()=>{$('#replay').click();notebook()}],
      ['Keyboard shortcuts',()=>openPanel('Replay shortcuts','<table><tr><td>Space</td><td>Play or pause</td></tr><tr><td>← / →</td><td>Step one second</td></tr><tr><td>I / O</td><td>Set loop start / end</td></tr><tr><td>B</td><td>Replay notes</td></tr><tr><td>Ctrl / ⌘ K</td><td>Find a tool</td></tr></table>')],
      ...events.map(([t,n])=>[clock(t)+' · '+n,()=>{$('#replay').click();jump(t)}]))
    const input=$('#searchTools')
    input.oninput=()=>{
      const list=$('#results')
      list.replaceChildren()
      for(const [label,fn] of items)if(label.toLowerCase().includes(input.value.trim().toLowerCase()))list.append(button(label,()=>{modal.close();fn()}))
      if(!list.children.length)list.textContent='No matching tools or events.'
    }
    input.onkeydown=e=>{if(e.key==='Enter')$('#results button')?.click()}
    input.oninput();input.focus()
  }
  on('commands',commands)
  $('#commands kbd').textContent=/Mac/.test(navigator.platform)?'⌘ K':'Ctrl K'
  document.addEventListener('keydown',e=>{
    if(modal.open||e.altKey)return
    if((e.ctrlKey||e.metaKey)&&e.code==='KeyK'){e.preventDefault();commands();return}
    if(e.ctrlKey||e.metaKey||document.body.matches('.engineering,.planning')||e.target.matches('input,textarea,select,#model'))return
    const fn={KeyB:notebook,KeyI:begin,KeyO:end,ArrowLeft:()=>jump(Math.max(0,time-1)),ArrowRight:()=>jump(Math.min(duration,time+1))}[e.code]
    if(fn){e.preventDefault();fn()}
  })
  document.querySelectorAll('button[title]').forEach(b=>{if(!b.textContent.trim())b.setAttribute('aria-label',b.title)})
  // Short labels keep all primary views on one row on narrow screens.
  const mobile=matchMedia('(max-width:550px)')
  function shortLabels(){
    for(const [id,title,short] of [['missions','Missions','Plan'],['tele','Telemetry','Data'],['twin','Digital twin','Twin'],['engineering','Engineering','Lab']]){
      $('#'+id).lastChild.textContent=mobile.matches?short:title
    }
  }
  shortLabels();mobile.addEventListener('change',shortLabels)
  if(location.hash!=='#sample-stop')$('#replay').click()
  window.updateStudio()
})()
