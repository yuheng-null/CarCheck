/* No browser or network needed. Load only the compiled model portion. */
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const file = process.argv[2] || path.join(__dirname,'../dist/CarCheck-Simulator.html');
const html = fs.readFileSync(file,'utf8');
const code = html.split('<script>')[1].split('// Offline simulator controls.')[0];
const scope = vm.compileFunction(code+'\nreturn {Trial,parseCSV,trainingProfile,fromTraining,fw:firmware};',[])();
assert.equal(WebAssembly.Module.imports(scope.fw).length,0);
assert(html.includes('Copyright (c) 2026 18439114865a-beep'));
assert(!html.includes('@@WASM@@') && !html.includes('cc_pair.h'));
assert.throws(()=>scope.parseCSV('x,y'));
// A 350 mm/s request rounds up past the firmware limit at 2621 counts/m.
for(const [start,cap,raw] of [[350,430,91],[250,250,65],[250,430,66]]) {
  const t=new scope.Trial(undefined,{start,cap});
  assert.equal(t.initial,raw);
  assert(!t.done);
}
// Exercise the same curve construction used by the offline dialog.
const drawingSource = html.slice(html.indexOf('// Local route editor.'),html.indexOf('function setupEditor()'));
const editor = vm.compileFunction(code+'\n'+drawingSource+'\nreturn {smoothRoute,lapLength,anchorsOf,initialTrack};',[])();
const campus=editor.initialTrack.pts, base=editor.lapLength(campus);
assert(Math.abs(base-24.36)<.015);
const anchors=editor.anchorsOf(campus);
assert(anchors.length>50 && anchors.length<70);
assert(Math.abs(editor.lapLength(editor.smoothRoute(anchors))-base)<.25);
const oval=Array.from({length:16},(_,i)=>[1.9*Math.cos(Math.PI*i/8),1.6*Math.sin(Math.PI*i/8)]);
const pathCSV=editor.smoothRoute(oval).map(p=>p.join(',')).join('\n');
const redrawn=new scope.Trial(scope.parseCSV(pathCSV),{mode:'single'});
redrawn.advance(40000);
assert(redrawn.trueLaps===1 && redrawn.minimum>.07);
// Only selected numeric fields from local result.json cross the import
// boundary. Data in the log is never executable and cannot initiate motion.
const record={
  direction:'B',mode:'train',folder:'DO_NOT_EXPORT',before:{boot_id:'PRIVATE_BOOT_ID'},
  setup:{sensor:'OV5640',
    panel:{course:0,counts_per_m:2800,pwm_cap:250,near:118,far:62,offset:0,min_contrast:26},
    parameters:{speed:95,steer_p:9,steer_d:3,slow:50,wheel_p:7,wheel_i:9,feed:70,bias_l:45,bias_r:45}},
  final:{stop_name:'trial_end',armed:0,running:0,mode:0,laps:2,best:104,best_ticks:18580},
  result:{candidate_raw:104,check_laps:[1,2]},
  laps:[1,2].map(laps=>({laps,flags:0,lap_speed:104,first_mm:3200,second_mm:20600,
                          error_p95:16,lap_ticks:18580}))
};
const ref=scope.trainingProfile(JSON.stringify(record));
assert.equal(ref.start,371);
for(const update of [f=>f.mode='short',f=>f.direction='arbitrary',f=>f.setup.panel.far=124,
    f=>f.setup.panel.offset=null,f=>f.laps[1].flags=32,f=>f.laps[0].lap_ticks=19000,
    f=>f.final.stop_name='ble_lost',f=>f.result.candidate_raw=105,
    f=>f.laps[1].error_p95=25,f=>f.setup.parameters.wheel_p=88]){
  const bad=structuredClone(record);update(bad);
  assert.throws(()=>scope.trainingProfile(JSON.stringify(bad)));
}
const compareRun=new scope.Trial(undefined,scope.fromTraining(ref));
compareRun.advance(38000);
const comp=compareRun.report();
assert(comp.comparison.matched && comp.comparison.complete && Math.abs(comp.comparison.delta_s)<1);
assert(!/(PRIVATE_BOOT_ID|DO_NOT_EXPORT)/.test(JSON.stringify(comp)));
assert.equal(new scope.Trial(undefined,{...scope.fromTraining(ref),kp:7}).compare().matched,false);
const trials=[];
for(const settings of [{},{reverse:true},{shadow:true,delay:20,slip:12}]){
  const t=new scope.Trial(undefined,settings);
  t.advance(242000);
  const r=t.report();
  assert.equal(r.session.reason,16);
  assert(r.closest.s>0 && r.closest.s<r.time_s && r.closest.along>=0);
  assert(Math.abs(Math.hypot(r.closest.px-r.closest.edgeX,r.closest.py-r.closest.edgeY)*1000-r.margin_mm)<.001);
  assert(!('gray' in r.closest) && !('values' in r.closest));
  assert.equal(r.session.gates,17);
  assert.equal(r.session.laps,8);
  assert.equal(r.laps.length,8);
  assert.equal(r.session.best,79);
  assert(r.margin_mm>60 && r.margin_mm<151 && r.progress>8 && r.progress<9);
  const values=r.laps.map(x=>[x.lap_speed,x.flags]);
  assert.equal(JSON.stringify(values),'[[66,0],[66,0],[72,32],[72,0],[72,0],[79,32],[79,0],[79,0]]');
  for(let i=0;i<r.laps.length;i++){
    const l=r.laps[i];
    assert(l.first_mm+l.second_mm>21000 && l.first_mm+l.second_mm<27000);
    assert(l.error_p95>=8 && l.error_p95<=24 && l.lap_ticks>20000 && l.lap_ticks<30000);
    if(i) assert(Math.abs(l.physicalLaps-r.laps[i-1].physicalLaps-1)<.015);
  }
  trials.push(r);
}
for(const setting of ['disconnect','cover','single','dark']){
  let t=new scope.Trial(undefined,setting==='single'?{mode:'single',start:430}:setting==='dark'?{contrast:18}:{});
  t.advance(3000);
  if(setting==='disconnect') t.online=false;
  if(setting==='cover') t.cover=true;
  let t0=t.tick;
  t.advance(242000);
  let r=t.report();
  assert(t.done);
  if(setting==='disconnect') assert(r.session.reason===15 && t.tick-t0<=251);
  if(setting==='cover') assert(r.session.reason===3 && t.tick-t0<=24);
  if(setting==='single') assert(r.progress>=1 && r.margin_mm>50 && r.time_s<100);
  if(setting==='dark') assert(!t.trueLaps && !r.session.best);
  trials.push(r);
}
// A slow command misses the first straight. Only a fresh confirmation
// at the other exit is allowed to move this run up by a single step.
for(const [rtt,raw] of [[600,104],[800,104],[850,95],[900,0]]){
  const t=new scope.Trial(undefined,{rtt,start:340,counts:2800,laps:5,cap:450});
  t.advance(242000);
  const r=t.report();
  assert.equal(r.session.best,raw);
  if(rtt<=800){
    assert.equal(r.session.gates,11);
    assert.equal(r.events.filter(e=>e.text.includes('重新确认')).length,1);
    assert.equal(JSON.stringify(r.laps.map(x=>[x.lap_speed,x.flags])),'[[95,0],[95,0],[104,32],[104,0],[104,0]]');
    assert(r.margin_mm>65 && r.session.reason===16);
  } else if(rtt===850){
    assert(r.session.reason===16 && r.laps.every(x=>x.lap_speed===95 && x.flags===0));
  } else assert(!t.tick && t.done && !t.trueLaps);
  trials.push(r);
}
if(process.argv[3]) fs.writeFileSync(process.argv[3],JSON.stringify(trials,null,2)+'\n');
console.log('Standalone WASM + leitingzhiche: '+trials.length+' scenarios, signed-off step rules, geometric laps and stop paths passed.');
