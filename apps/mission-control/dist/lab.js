const wheelNames=['Front left','Front right','Rear left','Rear right']
let selected=0,metric=0
const units=['RPM','m/s','Hz'],factors=[1,Math.PI*.07/60,20/60]
const samples=Array.from({length:601},(_,i)=>rpm(i/5).map(Number))
$('#wheels').innerHTML=wheelNames.map(n=>'<button>'+n+'<b></b><small></small></button>').join('')
const wheelButtons=[...document.querySelectorAll('#wheels button')]
wheelButtons.forEach((b,i)=>b.onclick=()=>{selected=i;renderLab()})
on('units',()=>{metric=(metric+1)%3;renderLab()})
$('#units').title='Cycle RPM, linear speed and encoder frequency'
function display(value){return ((metric===2?Math.abs(value):value)*factors[metric]).toFixed(metric===1?3:2)}
function renderLab(){
 const values=rpm(time)
 $('#units').textContent=units[metric]
 wheelButtons.forEach((b,i)=>{
  b.classList.toggle('active',selected===i)
  b.setAttribute('aria-pressed',selected===i)
  b.querySelector('b').textContent=display(+values[i])
  b.querySelector('small').textContent=units[metric]
 })
 $('#motion').textContent=velocity(time)===0?'Stationary':Math.abs(yawRate(time))>.02?'Turning':'Moving'
 $('#vitals').innerHTML=[['Ground speed',velocity(time).toFixed(3)+' m/s'],['Yaw rate',yawRate(time).toFixed(2)+' rad/s'],['Travelled',(recording?recording.sample(time).d:total*progress(time)).toFixed(2)+' m'],['Heading',(-(recording?recording.sample(time).heading:pos(progress(time))[2])*180/Math.PI).toFixed(1)+'°']].map(([label,v])=>'<div><small>'+label+'</small><b>'+v+'</b></div>').join('')
 $('#detail').textContent=wheelNames[selected]+' · '+['Wheel speed','Linear speed','Encoder frequency'][metric]
 $('#estimate').textContent=display(+values[selected])+' '+units[metric]
 const el=$('#trace'),p=el.getContext('2d'),[w,h]=size(el,p)
 p.clearRect(0,0,w,h)
 const points=samples.map(row=>metric===2?Math.abs(row[selected]):row[selected])
 const hi=Math.max(...points),lo=Math.min(...points),y=v=>h-7-(h-15)*(v-lo)/((hi-lo)||1)
 p.fillStyle='#2a3746'
 for(let i=0;i<=4;i++){p.fillRect(0,6+i*(h-14)/4,w,1);p.fillRect(w*i/4,5,1,h-12)}
 p.beginPath();points.forEach((v,i)=>p.lineTo(w*i/600,y(v)))
 p.strokeStyle='#60f5d2';p.lineWidth=1.7;p.stroke()
 p.lineTo(w,h);p.lineTo(0,h);p.closePath();p.fillStyle='#55ecd214';p.fill()
 p.fillStyle='#7effde';p.fillRect(w*time/duration,0,1,h)
 p.beginPath();p.arc(w*time/duration,y(points[Math.round(time*600/duration)]),4,0,Math.PI*2);p.fill()
}
function workspace(lab){
 document.body.classList.toggle('labmode',lab)
 $('#replay').classList.toggle('active',!lab)
 $('#tele').classList.toggle('active',lab)
 render()
}
on('replay',()=>workspace(false))
on('tele',()=>workspace(true))
on('incident',()=>{
 openPanel('Stop analysis · Waypoint 03','<small>SIMULATED EVENT</small><h3>Stop sign detected</h3><p>The mission requested zero speed at 00:59. The simulated rover took 2 seconds to stop and held position for 4 seconds.</p>'+[[58,'Approaching sign'],[59,'Target set to zero'],[61,'Stationary'],[65,'Navigation resumed']].map(([t,l])=>'<div class="stoprow"><code>'+clock(t)+'</code><span>'+l+'</span><button data-time="'+t+'">View replay</button></div>').join('')+'<p>These timings come from the demo scenario. Real stopping distance and camera latency remain unverified.</p>')
 document.querySelectorAll('[data-time]').forEach(b=>b.onclick=()=>{modal.close();jump(+b.dataset.time)})
})
new ResizeObserver(()=>{if(document.body.classList.contains('labmode'))renderLab()}).observe($('#trace'))
