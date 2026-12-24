// Exercise the real HTTP handler with synthetic observations, no ROS or serial access.
const { chromium }=require('playwright')
const {spawn}=require('node:child_process')
const assert=require('node:assert/strict')
const path=require('node:path')
const origin='https://karv2-mission-control-2489.racingskylark64.chatgpt.site'
const server=spawn('python3',['-B','-u','-c',`
from bridge.monitor import RoverFeed, handler, ThreadingHTTPServer
import sys
sys.path.insert(0, 'tests')
from test_rover_feed import Graph, status
from types import SimpleNamespace as Msg
import threading
now=[1.]
cache=RoverFeed(lambda:now[0])
graph=Graph()
cache.refresh(graph)
cache.receive('mcu',status())
cache.receive('tof',Msg(header=Msg(frame_id='tof_link'),radiation_type=1,range=.45,
                          min_range=.03,max_range=2.,field_of_view=.4))
cache.receive('imu', Msg(boot_id=123,mcu_stamp_us=100,valid=True,gyro_rad_s=[0.,0.,0.],accel_m_s2=[0.,0.,9.8],temperature_c=21.))
with ThreadingHTTPServer(('127.0.0.1',8765),handler(cache,'X'*43)) as http:
    threading.Thread(target=http.serve_forever,daemon=True).start()
    print('ready')
    sys.stdin.readline()
    now[0]+=1.2
    cache.refresh(graph)
    cache.receive('mcu',status(stamp=200))
    sys.stdin.readline()
    graph.clock=1
    cache.refresh(graph)
    sys.stdin.readline()
`],{cwd:path.resolve(__dirname,'..'),stdio:['pipe','pipe','inherit']})
;(async()=>{
 await new Promise((ok,fail)=>{
   server.once('exit',()=>fail(Error('Could not bind the isolated test server')))
   server.stdout.once('data',ok)
 })
 const browser=await chromium.launch({executablePath:process.env.CHROMIUM_PATH})
 try{
  const p=await browser.newPage()
  await p.context().grantPermissions(["local-network-access"],{origin})
  const errors=[]
  p.on('pageerror',e=>errors.push(String(e)))
  p.setDefaultTimeout(6000)
  // Serve the release assets at the expected origin, without fetching any remote site.
  await p.route(origin+'/**',route=>{
   const file=new URL(route.request().url()).pathname.slice(1)
   if(!/^[a-z]+\.(js|css|html)$/.test(file))return route.abort()
   return route.fulfill({path:path.resolve(__dirname,'../dist',file)})
  })
  await p.goto(origin+'/index.html')
  assert.equal(await p.locator('#demo').count(),0)
  assert.ok(await p.isDisabled('#save'))
  assert.ok(await p.isDisabled('#saveHealth'))
  for(const width of [320,390,1024,1360]){
   await p.setViewportSize({width,height:850})
   for(const page of ['overview','sensors','details','history']){
    await p.locator('[data-page='+page+']').click()
    assert.ok(await p.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),page+' '+width)
   }
  }
  await p.focus('#log')
  assert.equal(await p.evaluate(()=>document.activeElement.id),'log')
  assert.ok(await p.isHidden('#evidence'))
  await p.fill('#secret','X'.repeat(43))
  await p.click('#connect')
  await p.locator('[data-page=sensors]').click()
  await p.waitForFunction(()=>document.querySelector('#proximity').innerText.includes('0.450'))
  assert.equal(await p.innerText('#boot'),'123')
  assert.equal(await p.innerText('#ppr'),'Uncalibrated')
  assert.equal(await p.inputValue('#secret'),'')
  assert.ok(!p.url().includes('X'.repeat(43)))
  server.stdin.write('age\n')
  await p.waitForFunction(()=>document.querySelector('#tofState').dataset.state==='stale')
  assert.ok(!(await p.innerText('#proximity')).includes('0.450'))
  server.stdin.write('block\n')
  await p.waitForFunction(()=>document.querySelector('#connection').innerText.includes('Source rejected'))
  assert.ok(await p.isDisabled('#save'))
  assert.ok(await p.isHidden('#evidence'))
  assert.equal(await p.getAttribute('#mcuState','data-state'),'offline')
  await p.click('#disconnect')
  assert.equal(await p.getAttribute('#tofState','data-state'),'offline')
  await p.goto('http://127.0.0.1:8765/')
  await p.waitForFunction(()=>document.querySelector('#connection').innerText.includes('Source rejected'))
  assert.deepEqual(errors,[])
  console.log('PASS browser pairing, stale suppression, disconnect and same-origin monitor')
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1}).finally(()=>server.kill())
