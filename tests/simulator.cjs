/* No browser or network needed. Load only the compiled model portion. */
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const file = process.argv[2] || path.join(__dirname,'../dist/CarCheck-Simulator.html');
const html = fs.readFileSync(file,'utf8');
const code = html.split('<script>')[1].split('// Offline simulator controls.')[0];
const scope = vm.compileFunction(code+'\nreturn {Trial,parseCSV,fw:firmware};',[])();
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
const trials=[];
for(const settings of [{},{reverse:true},{shadow:true,delay:20,slip:12}]){
  const t=new scope.Trial(undefined,settings);
  t.advance(242000);
  const r=t.report();
  assert.equal(r.session.reason,16);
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
if(process.argv[3]) fs.writeFileSync(process.argv[3],JSON.stringify(trials,null,2)+'\n');
console.log('Standalone WASM + leitingzhiche: '+trials.length+' scenarios, signed-off step rules, geometric laps and stop paths passed.');
