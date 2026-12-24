// Each row contains relative seconds, x, y, yaw, forward speed and yaw rate.
function inspectOdom(data){
 const {schema,topic,frame,rows}=data
 if(schema!=='karv2.odom.v1'||![topic,frame].every(s=>typeof s==='string'&&s.length>0&&s.length<256)
  ||!Array.isArray(rows)||rows.length<2||rows.length>30000)throw Error('Invalid capture')
 let distance=0,xmin=Infinity,ymin=Infinity,xmax=-Infinity,ymax=-Infinity
 rows.forEach((r,i)=>{
  if(!Array.isArray(r)||r.length!==6||!r.every(n=>Number.isFinite(n)&&Math.abs(n)<1e8)
    ||(i?r[0]<=rows[i-1][0]:r[0]!==0))throw Error('Invalid sample')
  const [,x,y]=r
  if(i)distance+=Math.hypot(x-rows[i-1][1],y-rows[i-1][2])
  xmin=Math.min(xmin,x);xmax=Math.max(xmax,x);ymin=Math.min(ymin,y);ymax=Math.max(ymax,y)
 })
 return {distance,xmin,xmax,ymin,ymax}
}
function bindOdom(){
 const slider=$('#odomTime'),label=$('#odomInfo'),chart=$('#odomPlot'),detail=$('#odomDetail')
 $('#odomFile').onchange=async e=>{
  slider.hidden=chart.hidden=true
  detail.textContent=''
  try{
   const file=e.target.files[0]
   if(!file||file.size>8000000)throw Error()
   const data=JSON.parse(await file.text())
   const {distance,xmin,xmax,ymin,ymax}=inspectOdom(data),rows=data.rows
   const k=Math.min(720/Math.max(.1,xmax-xmin),320/Math.max(.1,ymax-ymin))
   const xy=([,x,y])=>[400+k*(x-(xmin+xmax)/2),190-k*(y-(ymin+ymax)/2)]
   label.textContent=data.topic+' · '+data.frame+' · '+rows.length+' samples · '+distance.toFixed(2)+' m traveled'
   slider.hidden=chart.hidden=false
   slider.max=slider.value=String(rows.length-1)
   slider.value=slider.max
   slider.oninput=()=>{
    const i=Number(slider.value),r=rows[i],c=chart.getContext('2d')
    c.clearRect(0,0,800,380)
    c.beginPath()
    rows.forEach(row=>c.lineTo(...xy(row)))
    c.strokeStyle='#5aeace';c.lineWidth=4;c.stroke()
    c.save();c.translate(...xy(r));c.rotate(-r[3])
    c.beginPath();c.moveTo(17,0);c.lineTo(-11,10);c.lineTo(-11,-10);c.closePath()
    c.fillStyle='#ffbd60';c.fill();c.restore()
    detail.textContent=r.map((n,j)=>['t ','X ','Y ','Yaw ','v ','ω '][j]+n.toFixed(3)+[' s',' m',' m',' rad',' m/s',' rad/s'][j]).join('  ·  ')
   }
   slider.oninput()
  }catch{label.textContent='Use a valid recorder JSON file under 8 MB with increasing timestamps.'}
 }
}
if(typeof module!=='undefined')module.exports=inspectOdom
