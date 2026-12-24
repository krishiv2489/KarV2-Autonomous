// Historical one-second lifted-wheel tests, technical handoff §8.
// FL FR RL RR and the separately reported mean. Units: RPM.
const bench = (() => {
  const sweep = [
    [0,0,0,0,0], [0,0,0,0,0], [9,9,5.9,0,6],
    [15.1,18,17.7,12.1,15.7], [24.1,27,26.6,21.1,24.7],
    [33.2,36,32.5,30.2,33], [45.2,45,41.4,36.2,41.9],
    [51.3,54,50.2,45.2,50.2], [60.3,66,62.1,57.3,61.4],
    [78.4,84,79.8,75.4,79.4], [81.4,90,82.8,75.4,82.4]
  ]
  const base = {kp:.35,ki:.8,ff:.45,cap:35,target:32.74,diameter:70,track:300,
    ppr:[19.9,20,20.3,19.9],offset:[0,0,0],yawBias:0}
  function interpolate(duty,wheel){
    const lower=Math.min(9,Math.floor(duty/10)),f=duty/10-lower
    return sweep[lower][wheel]*(1-f)+sweep[lower+1][wheel]*f
  }
  // An illustrative first-order plant, not a firmware or traction simulation.
  function simulate(p,wheel){
    let rpm=0,integral=0,limited=0,peak=0
    const response=[],dt=.01
    for(let i=0;i<=800;i++){
      const error=p.target-rpm
      const request=p.ff*p.target+p.kp*error+integral
      const applied=Math.max(0,Math.min(p.cap,request))
      if(i<800){
        if(request>p.cap) limited++
        if((request-applied)*error<=0)integral+=p.ki*error*dt
      }
      response.push([rpm,applied,p.target])
      peak=Math.max(peak,rpm)
      if(i<800)rpm+=(interpolate(applied,wheel)-rpm)*dt/.28
    }
    return {response,limited:limited/8,peak,rpm}
  }
  function issues(p,wheel){
    const max=interpolate(p.cap,wheel)
    const low=Math.abs(.12-.70*p.track/2000)
    const pulse=Math.PI*p.diameter/p.ppr[wheel]/low
    return {max,low,pulse,over:p.target>max,slow:low>1e-6&&pulse>600}
  }
  return {sweep,base,interpolate,simulate,issues}
})()
