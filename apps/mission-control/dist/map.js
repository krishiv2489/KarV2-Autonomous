const $=s=>document.querySelector(s),scene=$('#scene'),ctx=scene.getContext('2d')
let zoom=1,dx=0,dy=0,mode=1,angle=-.43,time=62,visible=[true,true,true,true],waypoints=[]
const route=[[-5,2],[-2.4,2],[-2,1.93],[-1.72,1.64],[-1.65,.62],[-1.5,.21],[-1.1,0],[1.22,0],[1.59,-.1],[1.84,-.5],[1.86,-1.48],[2,-1.87],[2.32,-2],[5,-2]]
let lengths=[0];route.slice(1).forEach(([x,y],i)=>lengths.push(lengths[i]+Math.hypot(x-route[i][0],y-route[i][1])))
function pos(f){let d=f*lengths.at(-1),i=1;while(i<lengths.length-1&&lengths[i]<d)i++
let [x,y]=route[i-1],a=route[i][0]-x,b=route[i][1]-y,k=(d-lengths[i-1])/(lengths[i]-lengths[i-1]);return [x+a*k,y+b*k,Math.atan2(b,a),i]}
function size(el,c){let w=el.clientWidth,h=el.clientHeight,d=Math.min(2,devicePixelRatio);if(el.width!==Math.round(w*d)||el.height!==Math.round(h*d)){el.width=Math.round(w*d);el.height=Math.round(h*d)}c.setTransform(d,0,0,d,0,0);return[w,h]}
function draw(){
let c=ctx,[w,h]=size(scene,c),s=zoom*Math.min(w/(w<540?19.4:17.9),(h-98)/(mode?9.75:10.25)),a=mode?angle:0,ca=Math.cos(a),sa=Math.sin(a),k=mode?.64:1
if(follow){
 const [x,y]=recording?recording.pose(time):pos(progress(time))
 dx=-s*(x*ca-y*sa);dy=-s*(y*ca+x*sa)*k
}
let pt=([x,y,z=0])=>[w*(w<540?.455:.49)+dx+s*(x*ca-y*sa),(h-14)*.5+dy+s*((y*ca+x*sa)*k-z*.8*mode)]
let g=c.createRadialGradient(w/2,h/2,0,w/2,h/2,w*.7);g.addColorStop(0,'#20303e');g.addColorStop(1,'#0b1016');c.fillStyle=g;c.fillRect(0,0,w,h)
function poly(points,fill,line,l=1){c.beginPath();points.forEach(p=>c.lineTo(...pt(p)));if(fill){c.closePath();c.fillStyle=fill;c.fill()}if(line){c.lineWidth=l;c.strokeStyle=line;c.stroke()}}
function rect(x,y,b,d,z=0,color='#293747',line){poly([[x,y,z],[x+b,y,z],[x+b,y+d,z],[x,y+d,z]],color,line)}
function box(x,y,b,d,z,color='#647689',base=0,side='#425569'){
let t=base+z
if(mode){rect(x-.04,y+.06,b+.06,d+.06,base,'#040c1580')
let X=sa<0?x:x+b
poly([[X,y,base],[X,y+d,base],[X,y+d,t],[X,y,t]],'#223348','#142032')
poly([[x,y+d,base],[x+b,y+d,base],[x+b,y+d,t],[x,y+d,t]],side,'#142032')}
rect(x,y,b,d,t,color,'#afc5d33d')}
if(visible[3])for(let i=-40;i<=40;i++){poly([[i,-40],[i,40]],null,'#91a9c212');poly([[-40,i],[40,i]],null,'#91a9c212')}
c.shadowColor='#020915';c.shadowBlur=23;c.shadowOffsetY=12;rect(-6.7,-4.4,13.4,8.8,0,'#1b2834','#677789');c.shadowBlur=0;c.shadowOffsetY=0
if(visible[3])for(let i=-13;i<14;i++){poly([[i/2,-4.4],[i/2,4.4]],null,'#98b6d31a');if(Math.abs(i)<9)poly([[-6.7,i/2],[6.7,i/2]],null,'#98b6d31a')}
// Perimeter details and directional markings on the floor.
if(visible[3]){
 for(let i=-6;i<=6;i++)for(let j=-4;j<=4;j++)rect(i-.018,j-.018,.036,.036,0,'#afc2d04a')
 for(let i=0;i<18;i++)rect(-2.97+i*.076,4.12,.04,.11,0,'#ecc06d')
 for(let [x,y] of [[-4.95,-.5],[4.75,1.95],[1.5,1.65],[-.72,-2.98]]){
  c.setLineDash([3,5]);poly([[x-.63,y-.24],[x+.63,y-.24],[x+.63,y+.24],[x-.63,y+.24],[x-.63,y-.24]],null,'#b2c9e246');c.setLineDash([])
  for(let j=-1;j<=1;j++)poly([[x+j*.26-.08,y-.11],[x+j*.26+.06,y],[x+j*.26-.08,y+.11]],null,'#abc4df6e',1.4)
 }
}
let items=recording?[...recording.objects]:labLayout()
items.sort((u,v)=>pt([u.x+u.b/2,u.y+u.d/2])[1]-pt([v.x+v.b/2,v.y+v.d/2])[1])
for(let {x,y,b,d,z,type} of items){
if(type==='wall'){c.shadowColor='#05081185';c.shadowBlur=10;c.shadowOffsetY=5;rect(x,y,b,d,0,'#07111e');c.shadowOffsetY=c.shadowBlur=0;box(x,y,b,d,z,'#a5b8cb');continue}
if(!visible[2])continue
if(type==='rack'){box(x,y,b,d,z,'#435870');for(let i=0;i<4;i++)box(x+.07,y+.05+i*.28,b-.14,.21,.07,'#62788d',z)}
if(type==='desk'){box(x,y,b,d,z,'#758493');for(let i=0;i<b-1;i+=.76){box(x+.13+i,y+.16,.42,.09,.25,'#273641',z,'#0d1925');rect(x+.14+i,y+.39,.37,.14,z,'#3c4953')}}
if(type==='case'||type==='crate'){let hot=type==='crate';box(x,y,b,d,z,hot?'#b7864c':'#50647a',0,hot?'#895633':'#334354');for(let i of [.16,.78])rect(x+b*i,y,.044,d,z,hot?'#e5b478':'#7d8fa0')}}
let [rx,ry,theta,idx]=recording?recording.pose(time):pos(progress(time));let drawn=recording?recording.line:route
function disk(x,y,z,r,col){c.beginPath();c.arc(...pt([x,y,z]),r,0,Math.PI*2);c.fillStyle=col;c.fill()}
if(visible[1]){
 let [gx,gy]=pt([rx,ry])
 let halo=c.createRadialGradient(gx,gy,0,gx,gy,3.3*s)
 halo.addColorStop(0,'#25eac535');halo.addColorStop(1,'#2094ff00')
 poly(arc(3.3),halo)
 function arc(r){return Array.from({length:101},(_,i)=>[rx+r*Math.cos(i*.062832),ry+r*Math.sin(i*.062832)])}
 for(let i=0;i<60;i++){
   let t=i*Math.PI/30
   poly([[rx+3.3*Math.cos(t),ry+3.3*Math.sin(t)],[rx+3.18*Math.cos(t),ry+3.18*Math.sin(t)]],null,'#67dfff70')
 }

for(let r of [1.1,2.2,3.3])poly(Array.from({length:101},(_,i)=>[rx+r*Math.cos(i*.062832),ry+r*Math.sin(i*.062832)]),null,'#39cbfb40')
for(let i=0;i<620;i++){let t=i*2.39996,u=Math.cos(t),v=Math.sin(t),dist=5.6
for(let {x,y,b,d,type} of items){let A=(x-rx)/u,B=(x+b-rx)/u,C=(y-ry)/v,D=(y+d-ry)/v,n=Math.max(Math.min(A,B),Math.min(C,D));if(n>0&&n<dist&&n<=Math.min(Math.max(A,B),Math.max(C,D)))dist=n}
if(dist<5.6){if(i%12===0)poly([[rx,ry,.12],[rx+u*dist,ry+v*dist,.15]],null,'#68d6ff1c');dist+=Math.sin(i*34)*.045;disk(rx+u*dist,ry+v*dist,.15,1.45,'#66d6ffed')}}}
c.lineCap='round';c.lineJoin='round'
if(visible[0]){c.setLineDash([6,6]);poly(drawn,null,'#c8d8e4',2);c.setLineDash([]);c.shadowColor='#00ffcb';c.shadowBlur=13;poly([...drawn.slice(0,idx),[rx,ry]],null,'#5affe0',3.3);c.shadowBlur=0}
waypoints=[]
if(visible[0])for(let [i,t] of (recording?recording.stops:[0,28,59,91,120]).entries()){let [x,y]=recording?recording.pose(t):pos(progress(t)),[X,Y]=pt([x,y]);waypoints.push([X,Y,t]);if(!recording&&i===2&&Math.hypot(rx-x,ry-y)<.7){c.strokeStyle="#ffbf51";c.beginPath();c.moveTo(X,Y);c.lineTo(X,Y-54);c.stroke();Y-=54;waypoints[i][1]=Y;y-=54*ca/(s*k);x-=54*sa/(s*k)}let col=!recording&&i===2?"#ffc364":t<=time?'#62f6d2':'#ccdae9';disk(x,y,0,14,col);disk(x,y,0,12,'#0f242c');c.font='bold 12px monospace';c.textAlign='center';c.fillStyle=col;c.fillText(String(i+1).padStart(2,'0'),X,Y+4)}
// Enlarged vehicle symbol
let orig=pt,mag=Math.max(1.08,52/s);pt=([x,y,z=0])=>orig([rx+mag*(x*Math.cos(theta)-y*Math.sin(theta)),ry+mag*(x*Math.sin(theta)+y*Math.cos(theta)),z*mag])
poly([[.28,-.14],[1.8,-.95],[1.8,.95],[.28,.14]],'#59f4d31a','#59f4d340')
box(-.36,-.24,.72,.48,.17,'#788999')
for(let x of [-.35,.14])for(let y of [-.35,.21]){box(x,y,.24,.14,.21,'#0c1117',0,'#080c11');for(let j=0;j<5;j++)rect(x+.05*j,y,.019,.14,.21,'#394653')}
box(-.34,-.24,.68,.48,.06,'#d1dae0',.19);rect(-.29,-.19,.58,.38,.25,'#385260');rect(.28,-.19,.055,.38,.25,'#64ffda')
for(let z of [.26,.31,.35]){c.beginPath();c.ellipse(...pt([-.08,0,z]),s*mag*.16,s*mag*.16*k,0,0,7);c.fillStyle=z==.31?'#40f9d2':'#0c1520';c.fill()}
$('.scale').style.width=s+'px'
if(w>540&&visible[3]){
 let x=36,y=h-117
 c.save();c.translate(x,y);c.rotate(a)
 c.fillStyle='#cedce5';c.beginPath();c.moveTo(0,-11);c.lineTo(7,8);c.lineTo(0,5);c.lineTo(-7,8);c.fill()
 c.restore();c.fillStyle='#a6bbcd';c.font='600 12px monospace';c.textAlign='center';c.fillText('Y−',x,y-16)
}
}
