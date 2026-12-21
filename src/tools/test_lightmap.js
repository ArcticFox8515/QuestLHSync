// Run after build_replay.bat: node src/tools/test_lightmap.js [path/to/qlhs-20261218-202126.txt]
// Exercise the browser worker using the native snapshot fixture.
'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const path=require('node:path');
const fixture=fs.readFileSync('build/tests/map/snapshot.txt','utf8');
const worker=fs.readFileSync(path.join(__dirname,'lightmap.js'),'utf8');

async function run() {
  let result;
  const self={postMessage(data) { result=structuredClone(data); }};
  async function match(name) {
    vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
    await self.onmessage({data:new Blob([fs.readFileSync('build/tests/map/'+name+'.txt')])});
    assert(!result.error,result.error);
    const mapping=result.mappings.at(-1);
    return {score:result.frames.at(-1).score,
      ids:Object.fromEntries(mapping.stations.map(s=>[s.serial,s.light+1]))};
  }
  const faded=await match('faded'), nearby=await match('nearby');
  const better=await match('better');
  const low=await match('fit10'), high=await match('fit53');
  console.log('retained',faded.score,'nearby',nearby.ids.A,'49/10/45',low.score,'49/53/45',high.score);
  assert(Math.abs(faded.score-.5625)<1e-9);
  const history=await match('history');
  assert.equal(history.ids.A,4);
  assert(Math.abs(history.score-(1+.8796*5950/20991)*.5)<1e-9);
  assert.deepEqual(better.ids,{A:3,B:4});
  assert(Math.abs(better.score-.8)<1e-9);
  assert.deepEqual(nearby.ids,{A:3,B:2});
  assert.deepEqual(low.ids,{F763:49,'14F7':10,'6EA8':45});
  assert.deepEqual(high.ids,{F763:49,'14F7':53,'6EA8':45});
  assert(high.score>low.score && Math.abs(low.score-.62608)<1e-4 && Math.abs(high.score-.64202)<1e-4);
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  const frame=(seq,t)=>`${t}000000 P 0 1 0 0 0 0 1 0 0 0 0 1 0\n${t}000000 D frame cam=2 seq=${seq} pose_t=${t/1000} blobs=0\n`;
  // Same near/far sweep as native Reconstruct().
  for(const z of [.99,1.01]) {
    vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
    let text='';
    for(let i=0;i<14;i++) {
      const x=.04*(i%7-3), d=Math.hypot(x,z), t=(100+i)*1000;
      text+=frame(i,t).replace('1 0 0 0',`1 0 0 ${x}`).replace('blobs=0','blobs=1')+
        `${t}000000 D observation cam=2 seq=${i} world=1 ray_valid=1 speed_deg_s=0 x10=100 y10=100 npx=4 O=${x},0,0 D=${-x/d},0,${z/d}\n`;
    }
    await self.onmessage({data:new Blob([text])});
    assert(!result.error,result.error);
    assert.equal(result.tracks.length,z<1?0:1);
    if(z>1) assert(result.tracks[0].length>0);
  }
  const depth=fs.readFileSync('build/tests/map/depth.txt','utf8');
  for(const separate of [false,true]) {
    vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
    const text=separate?depth.replace('100000000000 D light_source id=18',
      '100000000000 D light_distinct id=3 other=18\n$&')+'100000000000 D light_distinct id=18 other=3\n':depth;
    await self.onmessage({data:new Blob([text+frame(1,100050)])});
    assert(!result.error,result.error);
    assert.equal(result.tracks[17].at(-1).confidence>0,separate);
    assert(result.tracks[2].at(-1).p[0]>1.4);
    if(!separate) assert.equal(result.mappings.at(-1).stations.find(s=>s.serial==='B').light,2);
  }
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  // Restore an unpublished candidate. Silence past the threshold cannot
  // promote it; the next matching blob at exactly five seconds can.
  const pending=fs.readFileSync('build/tests/map/faded.txt','utf8')
    .replace('dirty=0','dirty=0 first=96').replace(/^.* D light_(station|fit) .*$/gm,'');
  const hit=(seq,t)=>frame(seq,t).replace('blobs=0','blobs=1')+
    `${t}000000 D observation cam=2 seq=${seq} world=1 ray_valid=1 speed_deg_s=0 x10=100 y10=100 npx=4 O=0,0,0 D=-.4472135955,0,.894427191\n`;
  await self.onmessage({data:new Blob([pending+hit(2,100999)+frame(3,101000)+hit(4,101000)])});
  assert(!result.error,result.error);
  assert.equal(result.tracks[0][0].frame,3);
  assert.equal(result.mappings[0].frame,3);
  // A cold-start snapshot with only two of three correspondences cannot
  // publish targets. The third match reconstructs all three from offsets.
  const cold=fs.readFileSync('build/tests/map/cold.txt','utf8')+
    '102000000000 D light_ray id=2 t=100 o=0,0,0 d=.4472135955,0,.894427191 radius=.01\n';
  const third=cold.match(/^.* D light_source id=2 .*$/m)[0].replace('id=2 p=1,0,2','id=3 p=0,1,2');
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  await self.onmessage({data:new Blob([cold+frame(1,102050)+third+'\n'+frame(2,102100)])});
  assert(!result.error,result.error);
  assert.equal(result.manual[0].fit,null);
  assert.equal(result.manual[0].stations.length,0);
  const recovered=result.manual.at(-1);
  assert.equal(recovered.frame,1);
  assert.equal(recovered.stations.length,3);
  assert(Math.abs(recovered.fit.offset[0]-.03)<1e-9 && Math.abs(recovered.fit.offset[1]-.01)<1e-9);
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  // The initial source has moved 1 cm since the saved pin. Later diagnostic
  // output claims a giant jump, but no input to the solver justifies it.
  let text=fixture.replace('light_source id=1 p=-1,0,2','light_source id=1 p=-1,0.01,2');
  text+='100060000000 D manual_cal_station serial=A valid=1 present=1 ideal=99,99,99\n';
  text+='100060000000 D manual_cal_output active=1 stations=2 yaw_deg=180 b=99,99,99\n';
  text+=frame(2,100100);
  // Force the matcher to exchange source IDs by exchanging the raw layout.
  text+='100110000000 D raw_station serial=A p=1,0,2 q=1,0,0,0\n';
  text+='100110000000 D raw_station serial=B p=-1,0,2 q=1,0,0,0\n';
  text+=frame(3,100150);
  text+='100160000000 D manual_cal_result ok=1 yaw_deg=0 b=0,0.25,0\n';
  text+=frame(4,100200);
  text+='100210000000 J event "manual calibration: cleared, back to the optical alignment"\n';
  text+=frame(5,100250);
  await self.onmessage({data:new Blob([text])});
  assert(!result.error,result.error);
  const state=i=>result.manual.findLast(m=>m.frame<=i);
  assert.equal(result.tracks[0][0].confidence,80/101);
  assert(Math.abs(state(0).fit.offset[1])<1e-9);
  assert.deepEqual(state(1),state(0));
  assert.deepEqual(state(2).stations.map(s=>s.light+1),[3,1]);
  assert.deepEqual(state(2).stations.map(s=>s.p),state(0).stations.map(s=>s.p));
  assert(Math.abs(state(3).fit.offset[1]-.25)<1e-9);
  assert.equal(state(4).stations.length,0);
  // A larger movement clears the existing margin once the saved fit is rescored.
  const moved=fixture.replace('light_source id=1 p=-1,0,2','light_source id=1 p=-1,0.06,2');
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  await self.onmessage({data:new Blob([moved])});
  assert(!result.error,result.error);
  assert(result.mappings.at(-1).stations.every(s=>Math.abs(s.p[1]-.03)<1e-9));
  assert(Math.abs(state(0).fit.offset[1]-.03)<1e-9);
  // Only A changes source. B's estimate moves with the shared fit, but its
  // manual position must stay fixed and its offset must absorb the movement.
  const handoff=fs.readFileSync('build/tests/map/nearby.txt','utf8').replace('100050000000 P',
    '100000000000 D light_pin serial=A ideal=-1,0,2 offset=0,0,0 anchored=1 light=1 ref=station recovering=0\n'+
    '100000000000 D light_pin serial=B ideal=1,0,2 offset=0,0,0 anchored=1 light=2 ref=station recovering=0\n100050000000 P');
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  await self.onmessage({data:new Blob([handoff])});
  assert(!result.error,result.error);
  assert.deepEqual(state(0).stations.map(s=>s.light+1),[3,2]);
  for(const pin of state(0).stations) {
    const estimate=result.mappings.at(-1).stations.find(s=>s.serial===pin.serial);
    assert(estimate.p[1]>.01);
    assert.equal(pin.p[1],0);
    assert(Math.abs(pin.offset[1]+estimate.p[1])<1e-9);
  }
  // Same IDs, same source positions, but a changed automatic estimate.
  const drift=fixture.replace('yaw=0 offset=0,0,0','yaw=0 offset=0,0.012,0');
  assert.notEqual(drift,fixture);
  vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
  await self.onmessage({data:new Blob([drift])});
  assert(!result.error,result.error);
  assert(Math.abs(result.manual.at(-1).fit.offset[1]-.012)<1e-9);
  if(process.argv[2]) {
    // The original recording is private. The native TrackingSpaceReset test
    // covers the same sequence without needing the file.
    vm.runInNewContext(worker+'\nreconstruct();',{self,TextDecoder});
    await self.onmessage({data:new Blob([fs.readFileSync(process.argv[2])])});
    assert(!result.error,result.error);
    const at=t=>state(result.frames.findLastIndex(f=>f.t<=t));
    const before=at(144), partial=at(167), after=at(175);
    assert.equal(before.stations.length,3);
    assert(partial.stations.every(s=>s.recovering));
    assert(after.stations.every(s=>!s.recovering));
    assert(Math.abs(after.fit.yaw*180/Math.PI+71.7)<.3);
    for(const old of before.stations) {
      const pin=s=>s.stations.find(p=>p.serial===old.serial);
      assert.deepEqual(pin(partial).p,old.p);
      assert.deepEqual(pin(after).offset,old.offset);
      assert.notEqual(pin(after).light,old.light);
      assert.notDeepEqual(pin(after).p,old.p);
    }
  }
  console.log('lightmap viewer: ok');
}
run().catch(e=>{ console.error(e); process.exitCode=1; });
