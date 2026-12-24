// Millimetres. X is forward, Y is left. Group IDs match the inspector.
function buildVehicle(spread) {
 const triangles=[],tau=2*Math.PI
 let group=0,offset=0,wheel=null
 function part(id,z=0){group=id;offset=z*spread;wheel=null}
 function triangle(a,b,c,col){triangles.push([a,b,c,col,group,wheel])}
 function face(a,b,c,d,col){triangle(a,b,c,col);triangle(a,c,d,col)}
 function box(x,y,z,l,w,h,col,rotate=0){
  function p(i,j,k){let u=i*l/2,v=k*h/2;return[x+u*Math.cos(rotate)-v*Math.sin(rotate),y+j*w/2,z+offset+u*Math.sin(rotate)+v*Math.cos(rotate)]}
  for(let q of [-1,1]){
   face(p(q,-1,-1),p(q,1,-1),p(q,1,1),p(q,-1,1),col)
   face(p(-1,q,-1),p(1,q,-1),p(1,q,1),p(-1,q,1),col)
   face(p(-1,-1,q),p(-1,1,q),p(1,1,q),p(1,-1,q),col)
  }
 }
 function drum(x,y,z,r,len,col,axis=2,n=32){
  function p(a,k,R=r){let u=R*Math.cos(a),v=R*Math.sin(a),s=len*k/2
   return axis===2?[x+u,y+v,z+s+offset]:axis===1?[x+u,y+s,z+v+offset]:[x+s,y+u,z+v+offset]}
  for(let i=0;i<n;i++){
   let a=i*tau/n,b=(i+1)*tau/n
   face(p(a,-1),p(a,1),p(b,1),p(b,-1),col)
   for(let k of [-1,1])triangle(p(a,k),p(b,k),p(a,k,0),col)
  }
 }
 const metal=0xa4b3c1,black=0x172330,dark=0x28394a,green=0x1e806a,cyan=0x48efcc
 part(7)
 for(let d of [-1,1]){
  box(0,110*d,42,340,20,20,metal)
  box(0,120*d,42,340,2,5,black)
  box(0,110*d,52,332,5,2,dark)
  box(160*d,0,42,20,200,20,metal)
  box(170*d,0,42,2,200,5,black)
  for(let e of [-1,1]){box(d*151,99*e,67,12,12,43,metal);drum(d*151,e*99,90,4,3,black,2,8)}
 }
 box(0,0,55,334,218,5,0x364959)
 part(7,30);box(0,0,89,314,214,4,0x465767)
 for(let d of [-1,1]){
  box(0,106*d,90,314,3,6,metal)
  box(156*d,0,90,3,212,6,metal)
  for(let i=-6;i<=6;i++)drum(i*22,99*d,92,2.7,2,black,2,8)
 }
 part(5)
 for(let i=0;i<4;i++){
  let x=i<2?110:-110,q=i%2?-1:1,y=(155+spread*58)*q
  drum(x,89*q,35,14,70,metal,1)
  drum(x,131*q,35,6,25+116*spread,dark,1)
  wheel=[x,y,i]
  drum(x,y,35,32,39,0x151d27,1,40)
  for(let j=0;j<28;j++){
   let a=j*tau/28
   box(x+33*Math.cos(a),y,35+33*Math.sin(a),4,40,5,0x293441,a)
  }
  for(let side of [-1,1]){
   drum(x,y+side*20,35,23,2,black,1)
   drum(x,y+side*21,35,19,2,metal,1)
   drum(x,y+side*22,35,15,2,0x314656,1)
   drum(x,y+side*23,35,7,3,0xd8e2e8,1,6)
   for(let j=0;j<6;j++)drum(x+11*Math.cos(j*tau/6),y+side*23,35+11*Math.sin(j*tau/6),2,2,j?metal:cyan,1,6)
  }
  wheel=null
  box(x,65*q,64,55,43,4,0x29608b)
  for(let j=-3;j<=3;j++)box(x+5*j,65*q,73,3,32,13,black)
 }
 part(6,62)
 box(-100,0,98,86,58,4,green)
 for(let j=-3;j<=3;j++)box(-110+j*4,0,106,2,27,12,metal)
 for(let j=-1;j<=1;j++)box(-138,18*j,106,17,14,14,metal)
 for(let j=0;j<20;j++)box(-125+j*3,25,102,1.4,4,5,0xf0c475)
 box(-78,-12,102,18,18,4,black)
 box(91,-43,99,53,32,4,black);box(87,-43,104,25,20,6,metal)
 for(let j=0;j<15;j++)for(let d of [-1,1])box(70+3*j,-43+14*d,102,1.6,2,3,0xe8c17c)
 part(4,68)
 box(88,49,99,29,23,4,0x308cbd);box(88,49,103,10,10,5,black)
 for(let i=0;i<6;i++)box(78+4*i,57,103,2,2,4,0xe8c17c)
 part(0,112)
 drum(0,0,99,49,12,black,2,56)
 drum(0,0,108,46,8,metal,2,56)
 drum(0,0,119,38,16,0x0b1723,2,56)
 drum(0,0,129,42,4,cyan,2,56)
 drum(0,0,137,44,13,0x2b3a49,2,56)
 drum(0,0,145,39,4,black,2,56)
 drum(0,0,147,23,3,0x36495a,2,48)
 drum(0,0,149,17,2,black)
 for(let j=0;j<4;j++)drum(31*Math.cos(j*tau/4),31*Math.sin(j*tau/4),148,2,2,metal,2,8)
 part(1,64)
 box(137,0,109,8,44,36,black);box(143,0,111,6,36,29,0x25556a)
 drum(151,0,111,13,13,black,0);drum(158,0,111,10,3,metal,0)
 drum(160,0,111,8,3,0x143769,0);drum(162,1,113,3,1,0x56d8ff,0)
 part(2,16)
 for(let q of [-1,1]){
  box(165,75*q,69,4,46,22,0x246493)
  for(let j of [-1,1]){drum(172,75*q+j*12,69,8,13,metal,0);drum(179,75*q+j*12,69,6.5,1,black,0)}
 }
 part(3,-10)
 box(172,0,43,4,24,15,green);box(175,0,43,4,12,8,black);box(178,0,43,2,5,3,cyan)
 return triangles
}

// Orthographic CPU rasterizer with a component ID buffer for picking.
function raster(width,height,faces,project,turns,selectedId){
 const pixels=new ImageData(width,height),rgba=new Uint32Array(pixels.data.buffer)
 const depth=new Float32Array(width*height).fill(-Infinity),ids=new Uint8Array(width*height).fill(255)
 const cache=new Map()
 function projectOnce(v,wheel){
  if(cache.has(v))return cache.get(v)
  let [x,y,z]=v
  if(wheel){
   let [cx,,i]=wheel,[cs,sn]=turns[i],dx=x-cx,dz=z-35
   x=cx+dx*cs-dz*sn;z=35+dx*sn+dz*cs
  }
  const out=project(x,y,z);cache.set(v,out);return out
 }
 for(let [p,q,r,color,id,axis] of faces){
  let [x,y,z]=projectOnce(p,axis),[u,v,d]=projectOnce(q,axis),[a,b,f]=projectOnce(r,axis)
  u-=x;v-=y;d-=z;a-=x;b-=y;f-=z
  let det=u*b-v*a
  if(Math.abs(det)<.001)continue
  const nx=(v*f-d*b)/det,ny=(d*a-u*f)/det
  let light=.54+.56*Math.max(0,(.8-.31*nx-.48*ny)/Math.hypot(nx,ny,1))
  const tint=id===selectedId?1:0
  const rgb=(0xff000000|(Math.min(255,(color&255)*light+18*tint)<<16)|(Math.min(255,((color>>8)&255)*light+25*tint)<<8)|Math.min(255,(color>>16)*light))
  const x0=Math.max(0,Math.ceil(x+Math.min(0,u,a))),x1=Math.min(width-1,Math.floor(x+Math.max(0,u,a)))
  const y0=Math.max(0,Math.ceil(y+Math.min(0,v,b))),y1=Math.min(height-1,Math.floor(y+Math.max(0,v,b)))
  for(let j=y0;j<=y1;j++){
   let t=(b*(x0-x)-a*(j-y))/det,l=(u*(j-y)-v*(x0-x))/det
   for(let i=x0;i<=x1;i++,t+=b/det,l-=v/det){
    if(t<-.00001||l<-.00001||t+l>1.00001)continue
    let k=j*width+i,h=z+t*d+l*f
    if(h>depth[k]){depth[k]=h;rgba[k]=rgb;ids[k]=id}
   }
  }
 }
 return {pixels,ids}
}
