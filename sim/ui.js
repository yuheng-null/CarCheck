// Offline simulator controls.
const el=id=>document.getElementById(id);
const put=(id,value)=>{ el(id).textContent=value; };
const segments=[
  ['start','起步目标',180,350,5,'mm/s'],['cap','提速上限',250,850,5,'mm/s'],
  ['kp','转向 P',1,30,1,''],['kd','转向 D',0,30,1,''],
  ['slow','弯道减速',0,75,5,'%'],['width','赛道宽度',.32,.56,.01,'m'],
  ['offset','起点偏移',-80,80,5,'mm'],['spread','左右电机增益差 ±',0,30,1,'%'],
  ['tau','电机时间常数',20,160,5,'ms'],['delay','图像延迟',0,130,5,'ms'],
  ['rtt','蓝牙往返',200,900,50,'ms'],['counts','编码器计数',800,24000,1,'次/m'],
  ['slip','转向滑移',0,45,1,'%'],['contrast','明暗差',12,200,2,'']
];
const params=Object.assign({},defaults);
let trial,course=initialTrack,playing=false,seek=0,last=0,credit=0,paintEpoch=0;
let backdrop,geo,previousLog='',previousEvents='';
const layout=()=>matchMedia('(max-width:720px)').matches;
function formatTime(v){
  let d=Math.round(10*v);
  return String(Math.floor(d/600)).padStart(2,'0')+':'+(d%600/10).toFixed(1).padStart(4,'0');
}
function fit(canvas){
  let w=canvas.clientWidth,h=canvas.clientHeight;
  let k=Math.min(window.devicePixelRatio||1,2);
  let x=Math.round(w*k),y=Math.round(h*k);
  if(canvas.width!==x || canvas.height!==y){ canvas.width=x; canvas.height=y; }
  const ctx=canvas.getContext('2d');
  ctx.setTransform(k,0,0,k,0,0);
  return {ctx,w,h,k};
}
function line(ctx,x,y,endX,endY){
  ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(endX,endY);ctx.stroke();
}
function courseLayer(){
  const world=el('world'),{w,h,k}=fit(world),m=trial.map;
  backdrop=document.createElement('canvas');
  backdrop.width=world.width;backdrop.height=world.height;
  const g=backdrop.getContext('2d');
  const phone=layout(), reserve=phone?64:54;
  let z=Math.min((w-8)/(m.w-.36),(h-reserve)/(m.h-.46));
  let x0=(w-m.w*z)/2,y0=(h-m.h*z)/2+(phone?8:0);
  geo={x0,y0,z,w,h,k};
  g.scale(k,k);
  g.strokeStyle='rgba(193,235,240,.057)';g.lineWidth=1;
  for(let i=w/2% (z/2);i<w;i+=z/2) line(g,i,0,i,h);
  for(let i=h/2% (z/2);i<h;i+=z/2) line(g,0,i,w,i);
  g.save();g.translate(x0,y0);g.scale(z,z);
  let path=new Path2D();
  path.moveTo(m.x[0],m.y[0]);
  for(let i=1;i<m.n;i++) path.lineTo(m.x[i],m.y[i]);
  path.closePath();
  g.lineJoin='round';
  g.shadowColor='#051d2f96';g.shadowBlur=12*k;g.shadowOffsetY=5*k;
  g.lineWidth=m.width+.036;g.strokeStyle='#8da7b5';g.stroke(path);
  g.shadowBlur=0;g.shadowColor='transparent';g.shadowOffsetY=0;
  g.lineWidth=m.width;g.strokeStyle='#f3f4ee';g.stroke(path);
  g.setLineDash([.068,.069]);g.lineWidth=.012;g.strokeStyle='#a8bbc4';g.stroke(path);g.setLineDash([]);
  for(let i=137;i<m.n;i+=Math.round(1.68/m.ds)){
    const n=(i+3)%m.n;
    g.save();g.translate(m.x[i],m.y[i]);
    g.rotate(Math.atan2(m.y[n]-m.y[i],m.x[n]-m.x[i]));
    g.fillStyle='#86a3b5';g.beginPath();g.moveTo(.059,0);g.lineTo(-.055,.059);g.lineTo(-.027,0);g.lineTo(-.055,-.059);g.fill();
    g.restore();
  }
  g.save();g.translate(m.x[0],m.y[0]);g.rotate(m.startYaw);
  let cell=m.width/10;
  for(let i=0;i<10;i++){
    g.fillStyle='#30485e';
    g.fillRect(i%2*cell-cell,i*cell-m.width/2,cell,cell);
  }
  g.restore();g.restore();
  g.lineWidth=1.4;g.strokeStyle='#aad0db';g.fillStyle='#b4d6df';g.font="11px Consolas,monospace";
  if(w-h>100){
    line(g,21,h-56,21+z*.5,h-56);line(g,21,h-60,21,h-52);line(g,21+z*.5,h-60,21+z*.5,h-52);
    g.fillText('0.5 m',21,h-65);
  }
}
function board(g,s){
  g.save();g.scale(s,s);
  const rect=(x,y,w,h,r,color)=>{
    g.fillStyle=color;g.beginPath();g.roundRect(x,y,w,h,r);g.fill();
  };
  g.shadowColor='#0515237d';g.shadowBlur=5;g.shadowOffsetY=2;
  rect(-.068,-.069,.216,.138,.019,'#132c39');
  g.shadowBlur=g.shadowOffsetY=0;
  rect(-.047,-.059,.163,.118,.013,'#009578');
  for(let sign of [-1,1]){
    rect(-.032,sign*.066-.009,.064,.018,.005,'#0b1b28');
    rect(.101,sign*.051-.01,.036,.02,.007,'#cbd9db');
    rect(-.029,sign*.043-.005,.090,.01,.002,'#abf5ae');
  }
  rect(-.019,-.033,.074,.066,.009,'#123044');
  rect(.076,-.054,.023,.108,.004,'#ffb540');
  g.fillStyle='#ff7623';g.beginPath();g.moveTo(.196,0);g.lineTo(.143,-.039);g.lineTo(.143,.039);g.closePath();g.fill();
  g.restore();
}
function drawMap(){
  let t=trial,canvas=el("world");
  if(!backdrop || geo.w!==canvas.clientWidth || geo.h!==canvas.clientHeight) courseLayer();
  let {z,x0,y0,k}=geo,g=canvas.getContext('2d');
  g.setTransform(1,0,0,1,0,0);g.clearRect(0,0,canvas.width,canvas.height);g.drawImage(backdrop,0,0);
  g.setTransform(z*k,0,0,z*k,x0*k,y0*k);
  g.lineCap='round';
  if(t.tail.length>1){
    g.beginPath();t.tail.forEach(([x,y],i)=>i?g.lineTo(x,y):g.moveTo(x,y));
    g.lineWidth=5.5/z;g.strokeStyle='#056c629c';g.stroke();
    g.lineWidth=3/z;g.strokeStyle='#20dfad';g.stroke();
  }
  g.save();g.translate(t.x,t.y);g.rotate(t.yaw);
  let lens=g.createLinearGradient(.06,0,.72,0);lens.addColorStop(0,'#fc8f018f');lens.addColorStop(1,'#ffb53920');
  const center=t.p.reference?.center??0,[near,n]=t.projection[27],[far,f]=t.projection[9];
  g.beginPath();g.moveTo(near,(-80-center)*n);g.lineTo(far,(-80-center)*f);
  g.lineTo(far,(80-center)*f);g.lineTo(near,(80-center)*n);g.closePath();
  g.fillStyle=lens;g.fill();g.lineWidth=1.3/z;g.strokeStyle='#e48b2e';g.stroke();
  board(g,Math.max(1.22,24/z/.24));g.restore();
  if(t.out){g.beginPath();g.arc(t.x,t.y,.31,0,2*Math.PI);g.lineWidth=3/z;g.strokeStyle='#ef7153';g.stroke();}
}
function cameraView(t=trial,id='sensor'){
  let g=el(id).getContext('2d');
  const pixels=g.createImageData(160,120);
  for(let y=0;y<120;y++) for(let x=0;x<160;x++){
    let v=t.gray[(y&~3)*160+x],i=(y*160+x)*4;
    pixels.data[i]=v; pixels.data[i+1]=v; pixels.data[i+2]=v; pixels.data[i+3]=255;
  }
  g.putImageData(pixels,0,0);g.imageSmoothingEnabled=false;
  g.drawImage(el(id),0,0,160,120,0,0,480,360);
  const cross=240+3*(trial.p.reference?.center??0);
  g.lineWidth=1.8;g.setLineDash([7,8]);g.strokeStyle='#142c3999';line(g,cross,0,cross,360);g.setLineDash([]);
  for(let i=0;i<25;i++) for(let j=0;j<3;j++){
    let x=t.values[fields.length+3*i+j];
    if(x<0 || x>159) continue;
    let y=(108-4*i)*3;
    g.beginPath();g.arc(x*3+1.5,y+1.5,3.9,0,Math.PI*2);
    g.fillStyle=j===2?'#f67819':'#08b4eb';g.fill();g.strokeStyle=j===2?'#88390d':'#005576';g.lineWidth=1.1;g.stroke();
  }
}
function closeView(){
  run(false);
  const m=trial.map,l=trial.lowAt,v=l.values;
  const g=el('zoom').getContext('2d');
  g.fillStyle='#102b3a';g.fillRect(0,0,800,600);
  function road(cx,cy,scale,x,y){
    g.save();g.translate(cx,cy);g.scale(scale,scale);g.translate(-x,-y);
    g.lineJoin='round';g.beginPath();g.moveTo(m.x[0],m.y[0]);
    for(let i=1;i<m.n;i++)g.lineTo(m.x[i],m.y[i]);
    g.closePath();g.strokeStyle='#f5f4eb';g.lineWidth=m.width;g.stroke();
    g.strokeStyle='#779ba6';g.lineWidth=2/scale;g.setLineDash([.055,.05]);g.stroke();
    g.restore();
  }
  const scale=605;
  road(400,300,scale,l.x,l.y);
  g.save();g.translate(400,300);g.scale(scale,scale);
  g.save();g.rotate(l.yaw);board(g,1);g.restore();
  g.translate(-l.x,-l.y);
  g.lineWidth=5/scale;g.strokeStyle='#ee7927';line(g,l.px,l.py,l.edgeX,l.edgeY);
  for(const [x,y] of [[l.px,l.py],[l.edgeX,l.edgeY]]){
    g.beginPath();g.arc(x,y,8/scale,0,2*Math.PI);g.fillStyle='#ff9540';g.fill();
    g.lineWidth=3/scale;g.strokeStyle='#723813';g.stroke();
  }
  g.restore();
  g.save();g.beginPath();g.roundRect(588,18,194,194,16);g.clip();
  g.fillStyle='#1f465b';g.fillRect(588,18,194,194);
  const z=182/Math.max(m.w,m.h);
  road(685,115,z,m.w/2,m.h/2);
  g.beginPath();g.arc(685+(l.x-m.w/2)*z,115+(l.y-m.h/2)*z,8,0,2*Math.PI);
  g.fillStyle='#ff922f';g.fill();g.lineWidth=3;g.strokeStyle='#523016';g.stroke();g.restore();
  cameraView(l,'closeSensor');
  put('closestValue',(trial.minimum*1000).toFixed(1)+' mm');
  put('detailTime','行驶 '+l.s.toFixed(2)+' s，沿中心线距起点 '+l.along.toFixed(2)+' m，车速 '+l.velocity+' mm/s。');
  put('zoomCaption','橙线从'+l.point+'连到该支路边界。右上角小图标出全程位置。');
  put('cameraCaption',roads[v[2]]+' · 偏差 '+v[3]+' px · 质量 '+v[11]+'% · 左右 PWM '+v[9]+' / '+v[10]+'‰');
  el('detail').showModal();el('detail').scrollTop=0;
}
function drawChart(){
  let {ctx:g,w,h}=fit(el('chart')),a=trial.chart;
  const left=36,top=11,bottom=h-16;
  let peak=250;
  for(let pair of a) peak=Math.max(peak,...pair);
  let max=Math.ceil(peak/200)*200, x=i=>left+(w-left-12)*i/199;
  let y=v=>bottom-v/max*(bottom-top);
  g.clearRect(0,0,w,h);g.lineWidth=1;g.strokeStyle='#e1e8e9';g.fillStyle='#5f777e';g.font='11px Consolas,monospace';
  for(let i of [0,.5,1]){
    let v=i*max;
    line(g,left,y(v),w-8,y(v));g.fillText(v,2,y(v)+4);
  }
  for(let i of [0,.5,1]) g.fillText(i===1?'0 s':(-10+10*i)+' s',x(199*i)-12,h-1);
  for(let j=0;j<2;j++){
    g.beginPath();g.lineWidth=2;g.strokeStyle=j?'#ce781e':'#008b85';
    a.forEach((p,i)=>i?g.lineTo(x(200-a.length+i),y(p[j])):g.moveTo(x(200-a.length),y(p[j])));
    g.stroke();
  }
}
function resultTable(s){
  let log=[trial.laps.length,trial.done,s.verdict].join();
  if(previousLog===log) return;
  previousLog=log;
  let b=el('laps');
  b.replaceChildren();
  function add(cells,warning){
    let r=b.insertRow();r.classList.toggle('warning',!!warning);
    cells.forEach(v=>r.insertCell().textContent=v);
  }
  if(!trial.auto && trial.done){
    add([1,trial.countRate(trial.initial),trial.runTime.toFixed(2),trial.p95()??'—',trial.trueLaps?'完成':'中止'],!trial.trueLaps);
  }else for(let d of trial.laps.slice().reverse()){
    let status=d.flags===32?'换速圈':d.flags?'风险':d.verdict===1?'可提速':d.verdict===2?'到上限':d.verdict===3?'到预算':d.verdict===4?'波动':d.verdict===5?'无收益':d.verdict===6?'误差增大':'复核中';
    add([d.laps,trial.countRate(d.lap_speed),(d.lap_ticks/200).toFixed(2),d.error_p95,status],d.flags || d.verdict>=4);
  }
  if(!b.rows.length) add(['—','—','—','—','等待首圈']);
}
function comparison(){
  const r=trial.p.reference;
  el('match').hidden=!r;
  if(!r) return;
  put('matchTitle','方向 '+r.direction+' · 第 '+r.numbers.join('、')+' 圈');
  let label='记录均值 '+r.seconds.toFixed(2)+' s · '+r.start+' mm/s · P95 '+r.p95.join(' / ')+' px';
  const delta=trial.compare();
  if(!delta) label+=' · 连续模式保留标定，单圈模式可对照时间';
  else {
    if(!delta.matched) label+=' · 参数已修改';
    if(delta.complete){
      label+=' · 模拟 '+trial.runTime.toFixed(2)+' s，差 '+(delta.delta_s>0?'+':'')+delta.delta_s.toFixed(2)+' s';
    }else if(trial.done) label+=' · 模拟未完圈';
  }
  put('matchSummary',label);
  put('matchDetails','每圈里程 '+r.metres.toFixed(2)+' m，模型长 '+trial.map.length.toFixed(2)+' m。近宽 '+r.near+' px，远宽 '+r.far+
      ' px，中线偏置 '+r.center+' px。轮速 P / I '+r.wheelP+' / '+(r.wheelI/10).toFixed(1)+'，PWM 上限 '+r.pwmLimit+'‰。');
}
function render(){
  let t=trial,s=t.snapshot(),a=t.plant,alarm=t.done && (s.reason!==16 && !t.trueLaps || t.out || s.phase===5);
  drawMap();cameraView();drawChart();resultTable(s);
  if(t.tick===0 || t.done) comparison();
  put('name',course.campus?'西海岸 · PVC 赛道':'自定义赛道');
  put('state',t.done?t.stopReason:!playing?(t.tick?'暂停':'就绪'):seek?'快进中':!t.online?'心跳中断':s.phase===1?'倒计时':s.road===2?'十字直行':s.pending_speed?'等待直道':'循迹中');
  el('flag').classList.toggle('alarm',alarm||!t.online);
  put('velocity',Math.round(a.vWorld*1000)); put('clock',formatTime(t.runTime));
  put('lapTitle',t.auto?'计时圈':'单圈进度');put('lapUnit',t.auto?'圈':'%');
  put('lap',t.auto?s.laps:clamp(Math.floor(100*t.progress/t.map.n),0,100));
  put('target',trial.countRate(s.speed||t.initial));put('minMargin',Math.round(t.minimum*1000));
  el('minMargin').style.color=t.minimum<.025?'#ffb481':'';
  put('dim','约 '+t.map.length.toFixed(2)+' m · 宽 '+Math.round(t.p.width*100)+' cm');
  put('road',roads[s.road]);el('road').classList.toggle('bad',![1,2].includes(s.road));
  put('err',s.error);put('turn',s.turn);put('quality',s.quality);put('age',s.age_ms);
  put('driveLabel',Math.round(a.vL*1000)+' / '+Math.round(a.vR*1000)+' mm/s');
  put('duty','PWM  '+s.pwm_l+' / '+s.pwm_r+' ‰');
  put('gate',t.auto?'十字通过 '+s.gates+' 次':'按模拟起点计时');
  let note;
  if(t.done){
    note=t.stopReason+'。';
    if(t.auto && s.reason===16) note+=verdicts[s.verdict]+'。';
    if(s.best) note+='已复核目标 '+trial.countRate(s.best)+' mm/s，两圈均值 '+(s.best_ticks/200).toFixed(2)+' s。';
    if(alarm) note+='本次结果不可用于提速。';
  }else if(!t.online) note='已停止发送心跳，继续仿真可观察车端超时保护。';
  else if(!t.auto) note='本次只跑一圈，目标速度固定。通过起点后记录耗时。';
  else if(!s.gates) note='首次通过十字后开始计时。两圈稳定才会小幅提速。';
  else if(s.finishing) note='正在收尾，等待直道停车。';
  else if(s.pending_speed) note='已确认下一档，等待连续 140 ms 的稳定直道。';
  else if(s.best) note='已复核 '+trial.countRate(s.best)+' mm/s，均值 '+(s.best_ticks/200).toFixed(2)+' s。当前目标 '+trial.countRate(s.speed)+' mm/s。';
  else note='计时中。已复核 '+s.confirmed+' / 2 圈，目标圈时波动不超过 4%。';
  if(el('courseNote').textContent!==note) put('courseNote',note);
  el('courseNote').classList.toggle('alert',!!alarm || !t.online);
  put("play",playing?'暂停':t.done?'再跑一次':t.tick?'继续仿真':'开始仿真');
  put("drop",t.online?"模拟断联":"已断联");put('blind',t.cover?'已遮挡':'遮住镜头');
  el('drop').classList.toggle('engaged',!t.online);el('blind').classList.toggle('engaged',t.cover);
  el('closest').disabled=!t.lowAt?.s && !t.out;
  el('drop').disabled=!t.auto || !t.online || t.done;el('blind').disabled=t.done || t.cover;el('skip').disabled=t.done;
  if(t.events.length!==previousEvents){
    previousEvents=t.events.length;
    el("events").replaceChildren(...t.events.map(e=>{
      let item=document.createElement("li"),tm=document.createElement("time");
      tm.textContent=formatTime(e.s); item.append(tm,e.text); return item;
    }));
  }
}

function draw(now){
  if(!playing) return;
  let dt=clamp((now-last)/1000,0,.09);last=now;
  credit=seek?3200:Math.min(3200,credit+dt*params.rate/DT);
  const start=performance.now();
  while(credit>=1 && !trial.done){
    let amount=Math.min(100,Math.floor(credit));
    trial.advance(amount); credit-=amount;
    if(seek && (trial.auto?trial.laps.length:trial.trueLaps)>=seek){ playing=false;seek=0;break; }
    if(performance.now()-start>15) break;
  }
  if(trial.done){ playing=false;seek=0; }
  if(now-paintEpoch>=33 || !playing){render();paintEpoch=now;}
  if(playing) raf=requestAnimationFrame(draw);
}
let raf=0;
function run(play,skip=false){
  cancelAnimationFrame(raf);
  playing=play; last=performance.now();credit=0;
  seek=skip?trial.laps.length+1:0;
  if(playing) raf=requestAnimationFrame(draw);
  render();
}
function updateControls(){
  const ref=params.reference, same=ref?.counts===params.counts;
  const step=ref?1:5;
  const hi=Math.min(850,Math.max(same?ref.start:0,step*Math.floor(6000000/(params.counts*step))));
  const lo=Math.min(same?ref.start:Infinity,Math.max(180,step*Math.ceil(200000/(params.counts*step))));
  const limit=params.mode==='auto'?Math.min(350,hi):hi;
  params.start=clamp(params.start,lo,limit);
  params.cap=clamp(params.cap,params.start,hi);
  el('start').min=lo;el('start').max=limit;el('cap').max=hi;
  el('start').step=el('cap').step=step;
  el('rtt').disabled=params.mode==='single';
  el('cap').disabled=params.mode==='single';
  for(let [key,,,,,unit] of segments){
    el(key).value=params[key];
    put(key+'Value',params[key]+(unit?' '+unit:''));
  }
  for(let mode of ["auto","single"]){
    let on=params.mode===mode;
    el(mode).classList.toggle('active',on);
    el(mode).setAttribute('aria-pressed',String(on));
  }
  el('direction').value=String(Number(params.reverse));
  el("shadow").checked=params.shadow;el("rate").value=params.rate;
  el('original').disabled=course===initialTrack;
}
function notifyError(err){
  el('notify').classList.add('show');put('notify',err.message);
}
function reset(play=false){
  updateControls();
  trial=new Trial(course,params);
  comparison();
  previousLog=previousEvents='';
  backdrop=null;
  el('notify').classList.remove('show');
  run(play);
}
function download(name,body,type){
  const link=document.createElement('a'),url=URL.createObjectURL(new Blob([body],{type}));
  link.href=url;link.download=name;link.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
}
for(let [k,label,lo,hi,step,unit] of segments){
  const wrapper=document.createElement('label'),output=document.createElement('output'),slider=document.createElement('input');
  wrapper.append(label,output,slider);output.id=k+'Value';slider.id=k;
  slider.type='range';slider.min=lo;slider.max=hi;slider.step=step;
  slider.oninput=()=>{ put(k+'Value',slider.value+(unit?' '+unit:'')); };
  slider.onchange=()=>{params[k]=Number(slider.value);el('scenario').value='custom';reset();};
  el('sliders').append(wrapper);
}
el('closest').onclick=closeView;
el('closeDetail').onclick=()=>el('detail').close();
el("play").onclick=()=>trial.done?reset(true):run(!playing);
el("reset").onclick=()=>reset();
el("restore").onclick=()=>{Object.assign(params,defaults);el('scenario').value='normal';reset();};
el("settingsGo").onclick=()=>el("settings").scrollIntoView({behavior:'smooth'});
el("replay").onclick=()=>{reset(true);el('name').scrollIntoView({behavior:'smooth'});};
el("single").onclick=()=>{params.mode="single"; reset();};
el("auto").onclick=()=>{params.mode="auto";reset();};
el("direction").onchange=e=>{params.reverse=!!Number(e.target.value);reset();};
el("skip").onclick=()=>run(true,true);
el("drop").onclick=()=>{trial.online=false;trial.event('停止模拟心跳');run(true);};
el("blind").onclick=()=>{trial.cover=true;trial.event('遮挡相机');run(true);};
el("rate").onchange=e=>{params.rate=Number(e.target.value);};
el("shadow").onchange=e=>{params.shadow=e.target.checked;el("scenario").value="custom";reset();};
el("scenario").onchange=e=>{
  let scenes={normal:{},shadow:{shadow:true,slip:12,delay:20},soft:{tau:125,spread:14,delay:65,slip:20},dark:{contrast:18}};
  let {reverse,mode,rate}=params;
  Object.assign(params,defaults,{reverse,mode,rate},scenes[e.target.value]);reset();
};
el("download").onclick=()=>download("CarCheck-sim.csv",
  "t_s,x_m,y_m,v_m_s,error_px,pwm_left_pm,pwm_right_pm,margin_mm,road,quality,lap,speed_raw,stop\n"+
  trial.trace.map(row=>row.join(',')).join('\n')+'\n','text/csv;charset=utf-8');
el("exportReport").onclick=()=>download("CarCheck-sim.json",JSON.stringify({...trial.report(),wasmBuild},null,2),'application/json');
el("csvMap").onclick=()=>download("CarCheck-track.csv",course.pts.map(p=>p.join(',')).join('\n')+'\n','text/csv;charset=utf-8');
el("csv").onchange=async e=>{
  const f=e.target.files[0],prev=course;
  if(!f) return;
  try{
    if(f.size>1e6) throw Error("赛道文件不能超过 1 MB。");
    course=parseCSV(await f.text());reset();
  }catch(err){ course=prev;updateControls();notifyError(err); }
  e.target.value='';
};
function loadReference(ref){
  Object.assign(params,fromTraining(ref));
  el('scenario').value='custom';reset();
  el('name').scrollIntoView({behavior:'smooth'});
}
el('reference').onchange=async e=>{
  const f=e.target.files[0];
  if(!f) return;
  const prev={...params};
  try{
    if(f.size>1e6) throw Error("训练文件不能超过 1 MB。");
    loadReference(trainingProfile(await f.text()));
  }catch(err){
    Object.assign(params,prev);updateControls();notifyError(err);
    el('notify').scrollIntoView({behavior:'smooth'});
  }
  e.target.value='';
};
el('sameRun').onclick=()=>loadReference(params.reference);
el('forget').onclick=()=>{
  Object.assign(params,defaults,{mode:"single",reverse:params.reverse,rate:params.rate,width:params.width});
  el('scenario').value='normal';reset();
};
el('original').onclick=()=>{course=initialTrack;reset();};
document.addEventListener('keydown',e=>{
  if(e.code==='Space' && e.target===document.body){e.preventDefault();el("play").click();}
});
document.addEventListener('visibilitychange',()=>{if(document.hidden && playing) run(false);});
window.addEventListener('resize',()=>{backdrop=null;render();});
put('build',wasmBuild);
reset();
