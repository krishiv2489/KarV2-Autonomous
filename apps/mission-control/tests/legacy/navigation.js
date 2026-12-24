// Browser simulation only. Metres, X right, Y down, radians clockwise.
const NavigatorLab=(()=>{
 const home={x:-5.5,y:2.2},dist=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y)
 const inside=(p,z,r=0)=>p.x>=z.x-r&&p.y>=z.y-r&&p.x<=z.x+z.b+r&&p.y<=z.y+z.d+r
 function grid(layout,mission){
  const solid=layout.concat(mission.zones.filter(z=>z.type!=='slow')),slow=mission.zones.filter(z=>z.type==='slow')
  const free=p=>Math.abs(p.x)<=6.3&&Math.abs(p.y)<=4&&!solid.some(z=>inside(p,z,.300001))
  const limit=p=>slow.reduce((v,z)=>inside(p,z,.05)?Math.min(v,z.speed):v,mission.speed)
  const index=p=>(Math.round(p.y*10)+44)*135+Math.round(p.x*10)+67
  const point=i=>({x:(i%135-67)/10,y:(Math.floor(i/135)-44)/10})
  const speed=Float64Array.from({length:135*89},(_,i)=>free(point(i))?limit(point(i)):0)
  function find(start,goal){
   if(!free(start)||!free(goal))return null
   let end=index(goal),first=index(start)
   if(!speed[first]||!speed[end])return null
   const heap=[],prev=new Int32Array(speed.length).fill(-1),best=new Float64Array(speed.length).fill(Infinity)
   function push(i,g,parent){
    prev[i]=parent;best[i]=g
    let n=heap.length,entry={i,g,f:g+dist(point(i),goal)/mission.speed}
    while(n){let k=(n-1)>>1;if(heap[k].f<=entry.f)break;heap[n]=heap[k];n=k}
    heap[n]=entry
   }
   function pop(){
    const head=heap[0],tail=heap.pop()
    if(heap.length){
     let n=0
     while(n*2+1<heap.length){
      let k=n*2+1;if(k+1<heap.length&&heap[k+1].f<heap[k].f)k++
      if(heap[k].f>=tail.f)break
      heap[n]=heap[k];n=k
     }
     heap[n]=tail
    }
    return head
   }
   push(first,0,-1)
   while(heap.length){
    const {i,g}=pop()
    if(g>best[i])continue
    if(i===end){
     const path=[]
     for(let k=i;k!==-1;k=prev[k])path.push(point(k))
     path.reverse()
     if(dist(start,path[0])>1e-8)path.unshift({x:start.x,y:start.y})
     return path
    }
    for(let x=-1;x<=1;x++)for(let y=-1;y<=1;y++){
     if(!x&&!y)continue
     let n=i+x+y*135
     if(!speed[n]||(x&&y&&(!speed[i+x]||!speed[i+y*135])))continue
     let h=g+(x&&y?Math.SQRT2:1)/10/Math.min(speed[i],speed[n])
     if(h<best[n]-1e-8)push(n,h,i)
    }
   }
   return null
  }
  return {free,limit,find}
 }
 function plan(world,start,goals){
  let at=start,elapsed=0,d=0,edges=[],arrivals=[],blocked='',heading=start.heading||0
  function add(b,seconds,kind,angle){
   let length=dist(at,b)
   edges.push({a:at,b,t:elapsed,end:elapsed+seconds,d,length,kind,heading,angle,v:length/seconds})
   elapsed+=seconds;d+=length;heading+=angle;at=b
  }
  for(const dest of goals){
   const path=world.find(at,dest)
   if(!path){blocked=dest.name;break}
   for(let i=1;i<path.length;i++){
    const b=path[i],dir=Math.atan2(b.y-at.y,b.x-at.x),delta=Math.atan2(Math.sin(dir-heading),Math.cos(dir-heading))
    if(Math.abs(delta)>.001)add(at,Math.abs(delta)/.9,'Turning',delta)
    add(b,dist(at,b)/Math.min(world.limit(at),world.limit(b)),'Driving',0)
   }
   arrivals.push({t:elapsed,dest})
   if(dest.wait)add(at,dest.wait,dest.action,dest.action==='Scan'?2*Math.PI:0)
  }
  return {edges,duration:elapsed,length:d,blocked,arrivals,start}
 }
 function sample(plan,t){
  const e=plan.edges
  let a=0,b=e.length
  while(a<b){let i=(a+b)>>1;if(e[i].end<=t)a=i+1;else b=i}
  const k=e[a]
  if(!k)return {...(e.at(-1)?.b||plan.start),heading:e.length?e.at(-1).heading+e.at(-1).angle:plan.start.heading||0,d:plan.length,v:0,omega:0,i:e.length,kind:'Complete'}
  const f=Math.max(0,(t-k.t)/(k.end-k.t))
  return {x:k.a.x+(k.b.x-k.a.x)*f,y:k.a.y+(k.b.y-k.a.y)*f,d:k.d+k.length*f,heading:k.heading+k.angle*f,omega:-k.angle/(k.end-k.t),v:k.v,i:a,kind:k.kind}
 }
 function demo(){
  return {name:'Indoor lab patrol',speed:.15,back:true,points:[
   {x:-2.1,y:1.8,name:'West corridor',action:'Visit',wait:0},
   {x:.9,y:.1,name:'Inspection bay',action:'Scan',wait:4},
   {x:2.1,y:-2.6,name:'North aisle',action:'Wait',wait:3},
   {x:5.3,y:-1.6,name:'Loading bay',action:'Visit',wait:0}
  ],zones:[{x:-2.9,y:1.2,b:1.8,d:1.4,type:'slow',speed:.06},{x:2.9,y:-2.7,b:.9,d:1.1,type:'block'},{x:4.1,y:-4.1,b:2.2,d:1.8,type:'keep'}]}
 }
 function validate(m){
  const check=ok=>{if(!ok)throw Error('Invalid mission. Check coordinates, actions and speed.')}
  const num=(v,min,max)=>Number.isFinite(v)&&v>=min&&v<=max
  const name=n=>typeof n==='string'&&n.trim()&&n.length<=48
  const coord=p=>num(p.x,-6.6,6.6)&&num(p.y,-4.3,4.3)&&[p.x,p.y].every(v=>Math.abs(v*10-Math.round(v*10))<1e-6)
  check(name(m.name)&&num(m.speed,.02,.3)&&typeof m.back==='boolean')
  check([m.points,m.zones].every(a=>Array.isArray(a)&&a.length<=100))
  for(const p of m.points)check(name(p.name)&&coord(p)&&['Visit','Wait','Scan','Review'].includes(p.action)&&(['Wait','Scan'].includes(p.action)?num(p.wait,1,300):p.wait===0))
  for(const z of m.zones)check(coord(z)&&['block','keep','slow'].includes(z.type)&&num(z.b,.2,13.2)&&num(z.d,.2,8.6)&&z.x+z.b<=6.601&&z.y+z.d<=4.301&&(z.type!=='slow'||num(z.speed,.01,.3)))
  return m
 }
 return {grid,plan,sample,dist,inside,home,demo,validate,labLayout}
})()
if(typeof module!=='undefined')module.exports=NavigatorLab
function labLayout(){
let walls=[[-6.7,-4.4,13.4,.14],[-6.7,-4.4,.14,8.8],[6.56,-4.4,.14,8.8],[-6.7,4.26,3.7,.14],[-1.6,4.26,8.3,.14],[-6.6,.7,3.85,.15],[-2.9,-4.4,.15,2.2],[-2.9,-1,.15,1.8],[-2.9,-1.1,3.46,.15],[.42,-4.4,.15,1.4],[.42,-1.74,.15,.72],[3.05,-.72,3.6,.15],[3.05,-.7,.15,2.38],[3.05,3,.15,1.26],[-.65,1.02,3.8,.15],[-.65,1.1,.15,1.48],[-.65,3.7,.15,.6]]
let items=[]
function add(x,y,b,d,z,type){items.push({x,y,b,d,z,type})}
walls.forEach(r=>add(...r,.51,'wall'))
for(let i=0;i<3;i++){add(-6.21,-3.94+i*1.38,.68,1.18,.55,'rack');add(5.46,-.19+i*1.43,.73,1.19,.5,'rack');add(-2.34+i*.81,-4,.69,.62,.45,'case')}
for(let x of [-5.1,-1.64,.08,3.55])add(x,x< -3?-2.58:x<0?-2.5:2.3,1.33,.69,.39,'desk')
add(1.74,3.38,.82,.62,.51,'case');add(4.41,2.12,.66,.59,.48,'case')
add(-4.55,3.15,.65,.59,.45,'case');add(-3.75,3.15,.65,.59,.45,'case')
add(3.64,-4.06,2.3,.65,.41,'desk');add(-.6,-.83,.6,.51,.48,'crate')
return items
}
