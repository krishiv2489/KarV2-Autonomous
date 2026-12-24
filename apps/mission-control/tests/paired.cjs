// Exercise the real HTTP handler with synthetic observations, no ROS or serial access.
const { chromium }=require('playwright')
const {spawn}=require('node:child_process')
const assert=require('node:assert/strict')
const path=require('node:path')
const origin='https://karv2-mission-control-2489.racingskylark64.chatgpt.site'
const server=spawn('python3',['-B','-u','-c',`
from bridge.monitor import Cache, handler, ThreadingHTTPServer
from types import SimpleNamespace as Msg
import threading,sys
now=[1.]
cache=Cache(lambda:now[0])
cache.receive('tof',Msg(header=Msg(frame_id='tof_link'),radiation_type=1,range=.45,
                          min_range=.03,max_range=2.,field_of_view=.4))
cache.receive('imu', Msg(valid=True,gyro_rad_s=[0.,0.,0.],accel_m_s2=[0.,0.,9.8],temperature_c=21.))
with ThreadingHTTPServer(('127.0.0.1',8765),handler(cache,'X'*43)) as http:
    threading.Thread(target=http.serve_forever,daemon=True).start()
    print('ready')
    sys.stdin.readline()
    now[0]+=5.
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
  await p.goto(origin+'/monitor.html')
  await p.fill('#secret','X'.repeat(43))
  await p.click('#connect')
  await p.locator('[data-page=sensors]').click()
  await p.waitForFunction(()=>document.querySelector('#proximity').innerText.includes('0.450'))
  assert.equal(await p.inputValue('#secret'),'')
  assert.ok(!p.url().includes('X'.repeat(43)))
  server.stdin.write('age\n')
  await p.waitForFunction(()=>document.querySelector('#tofState').dataset.state==='stale')
  assert.ok(!(await p.innerText('#proximity')).includes('0.450'))
  await p.click('#disconnect')
  assert.equal(await p.getAttribute('#tofState','data-state'),'offline')
  await p.goto('http://127.0.0.1:8765/')
  await p.waitForFunction(()=>document.querySelector('#tofState').dataset.state==='stale')
  assert.deepEqual(errors,[])
  console.log('PASS browser pairing, stale suppression, disconnect and same-origin monitor')
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1}).finally(()=>server.kill())
