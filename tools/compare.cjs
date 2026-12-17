/* Compare a local training candidate to a single lap with the bundled model.
   Never connect to the car or change any settings. Run from a trusted build. */
'use strict';
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const {parseArgs}=require('node:util');

function localText(file){
  if(fs.statSync(file).size>1e6) throw Error('文件大小超过 1 MB。');
  return fs.readFileSync(file,'utf8');
}

function compare(file,options){
  const html=localText(path.join(__dirname,'../dist/CarCheck-Simulator.html'));
  const source=html.split('<script>')[1]?.split('// Offline simulator controls.')[0];
  if(!source) throw Error('请重新生成 CarCheck-Simulator.html。');
  // Only the fixed local distribution provides executable code. Read JSON
  // and centreline files as data after the simulator has been loaded.
  const model=vm.compileFunction(source+'\nreturn {Trial,trainingProfile,fromTraining,parseCSV,wasmBuild};',[])();
  const reference=model.trainingProfile(localText(file));
  const course=options.track?model.parseCSV(localText(options.track)):undefined;
  const parameters=model.fromTraining(reference);
  if(options.width!==undefined){
    const w=Number(options.width);
    if(!Number.isFinite(w) || w<.32 || w>.56) throw Error('赛道宽度需要在 0.32–0.56 米之间。');
    parameters.width=w;
  }
  parameters.reverse=!!options.reverse;
  const trial=new model.Trial(course,parameters);
  trial.advance(38000);
  const result=trial.report();
  return {...result,wasmBuild:model.wasmBuild};
}
module.exports={compare};
if(require.main===module){
  try{
    const {values,positionals}=parseArgs({allowPositionals:true,options:{
      reverse:{type:'boolean'},track:{type:'string'},width:{type:'string'},help:{type:'boolean'}
    }});
    if(values.help || positionals.length!==1){
      console.error('node tools/compare.cjs <result.json> [--reverse] [--track course.csv] [--width 0.45]');
      if(!values.help) process.exitCode=2;
    }else{
      const report=compare(positionals[0],values);
      console.log(JSON.stringify(report,null,2));
      if(!report.comparison?.complete) process.exitCode=1;
    }
  }catch(e){
    console.error('复算失败。',e.message);
    process.exitCode=2;
  }
}
