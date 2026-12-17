/* Local, deterministic experiment. World coordinates in metres, positive yaw
   turns right. Only the raster camera and counters enter firmware control. */
const clamp = (v,low,high) => Math.min(high,Math.max(low,v));
const DT=.005, TYRE=.075, TRACK=.132, PPM=300;
const stops=['未启动','按键停车','画面超时','丢线','轮向异常','堵转','超速','十字超时','时间上限','起点画面','未验轮','定时异常','相机故障','车轮未停','轮线错接','心跳中断','训练结束','主动停车','未授权','十字间距异常','偏离风险'];
const verdicts=['收集数据','可提速','达到上限','剩余预算不足','圈时不稳定','提速无收益','误差增加','风险超限'];
const roads=['丢线','双边','十字','单边'];
const defaults={mode:'auto',reverse:false,width:.45,start:250,cap:430,kp:9,kd:3,slow:50,
  slip:0,spread:7,tau:45,contrast:168,delay:5,rtt:400,counts:2621,reference:null,offset:0,shadow:false,rate:16,laps:11};
const initialTrack = @@TRACK@@;
const fields = @@KEYS@@;
const R=Object.fromEntries(fields.map((key,i)=>[key,i]));
const firmware = new WebAssembly.Module(Uint8Array.from(atob("@@WASM@@"),c=>c.charCodeAt(0)));
const round = v => Math.round(v*1000)/1000;

function parseCSV(raw){
  const pts=raw.trim().split(/\r?\n/).map(line=>line.trim().split(/[,，\s]+/).map(Number));
  if (pts.length<12 || pts.length>12000 ||
      pts.some(p=>p.length!==2 || p.some(n=>!Number.isFinite(n) || Math.abs(n)>100)))
    throw Error("每行填写 x,y 两列米数。需要 12 到 12000 个中心点，不带表头。");
  return {pts,campus:false};
}

// Import only scalar calibration data and the two clean laps. No device
// identifier, token, connection URI, arbitrary text or paths in a report.
function trainingProfile(text){
  const invalid=()=>{throw Error("请选择训练目录内有两圈合格候选的 OV5640 result.json。");};
  let data;
  try{ data=JSON.parse(text); }catch(err){invalid();}
  const get=(n,min,max)=>Number.isInteger(n)&&n>=min&&n<=max?n:invalid();
  const {mode,setup,final,result,direction,laps}=data||{};
  if(mode!=="train" || !["A","B"].includes(direction) || setup?.sensor!=="OV5640" ||
     final?.stop_name!=="trial_end" || final.armed || final.running || final.mode!==0 ||
     !Array.isArray(laps) || laps.length>24 || laps.length!==final.laps ||
     !Array.isArray(result?.check_laps) || result.check_laps.length!==2) invalid();
  const a=setup.panel,b=setup.parameters;
  if(a?.course!==0 || !b) invalid();
  const counts=get(a.counts_per_m,800,24000), raw=get(result.candidate_raw,20,600);
  if(raw!==final.best || raw*10000>850*counts) invalid();
  const [m,n]=result.check_laps.map(x=>get(x,1,laps.length));
  if(n!==m+1) invalid();
  const pair=[m,n].map(i=>{
    let s=laps[i-1];
    if(s?.laps!==i || s.flags!==0 || s.lap_speed!==raw) invalid();
    const mm=get(s.first_mm,1600,42000)+get(s.second_mm,1600,42000);
    if(mm<7000 || mm>55000) invalid();
    return {ticks:get(s.lap_ticks,1600,240000),mm,p95:get(s.error_p95,0,24)};
  });
  const total=pair[0].ticks+pair[1].ticks;
  if(Math.floor(total/2)!==final.best_ticks || Math.abs(pair[0].ticks-pair[1].ticks)*50>total) invalid();
  const near=get(a.near,40,220),far=get(a.far,16,Math.min(140,near));
  return {start:Math.round(10000*raw/counts),raw,counts,kp:get(b.steer_p,1,30),kd:get(b.steer_d,0,30),
    slow:get(b.slow,0,75),wheelP:get(b.wheel_p,1,80),wheelI:get(b.wheel_i,0,100),feed:get(b.feed,0,800),
    biasL:get(b.bias_l,0,250),biasR:get(b.bias_r,0,250),pwmLimit:get(a.pwm_cap,100,850),
    near,far,center:get(a.offset,-25,25),minContrast:get(a.min_contrast,10,100),
    direction,numbers:[m,n],seconds:total/400,metres:(pair[0].mm+pair[1].mm)/2000,p95:pair.map(s=>s.p95)};
}
function fromTraining(reference){
  const {start,counts,kp,kd,slow}=reference;
  return {mode:'single',start,counts,kp,kd,slow,reference};
}

class Course {
  constructor(data,width,reverse){
    const input=data.pts.slice();
    if(reverse) input.splice(1,input.length-1,...input.slice(1).reverse());
    let minX=Infinity,minY=Infinity,maxX=-Infinity,maxY=-Infinity,len=0;
    this.campus=data.campus;
    this.width=width;
    const s=[0];
    input.push(input[0]);
    for(let i=0;i<input.length;i++){
      const [x,y]=input[i];
      minX=Math.min(minX,x); minY=Math.min(minY,y);
      maxX=Math.max(maxX,x); maxY=Math.max(maxY,y);
      if(i>0) len+=Math.hypot(x-input[i-1][0],y-input[i-1][1]);
      s[i]=len;
    }
    this.w=maxX-minX+1.35; this.h=maxY-minY+1.35;
    if(len<3.99999 || len>55.00001 || this.w*this.h>112 || this.w>15 || this.h>15)
      throw Error("中心线闭合长度需在 4–55 米内，场地过大时请先校正单位。");
    this.length=len; this.n=Math.round(len/.008);
    this.ds=len/this.n;
    const X=this.x=new Float64Array(this.n), Y=this.y=new Float64Array(this.n);
    let i=0;
    for(let k=0;k<this.n;k++){
      let goal=k*this.ds;
      while(s[i+1]<=goal) i++;
      let u=(goal-s[i])/(s[i+1]-s[i]);
      X[k]=input[i][0]*(1-u)+input[i+1][0]*u-minX+.675;
      Y[k]=input[i][1]*(1-u)+input[i+1][1]*u-minY+.675;
    }
    this.startYaw=Math.atan2(Y[4]-Y[this.n-4],X[4]-X[this.n-4]);
    this.raster();
  }
  raster(){
    // A union of discs gives a continuous, antialiased PVC strip even at
    // the crossing. The display overlays never enter the sensor pixels.
    this.cols=Math.ceil(this.w*PPM);
    this.rows=Math.ceil(this.h*PPM);
    let pixels=this.pixels=new Uint8Array(this.cols*this.rows);
    pixels.fill(44);
    let radius=this.width*.5*PPM;
    for(let k=0;k<this.n;k++){
      const cx=this.x[k]*PPM,cy=this.y[k]*PPM;
      for(let y=Math.ceil(cy-radius);y<=cy+radius;y++){
        const span=Math.sqrt(Math.max(0,radius*radius-(cy-y)**2)), a=cx-span, b=cx+span;
        const p=y*this.cols, lo=Math.ceil(a),hi=Math.floor(b);
        if(hi>=lo) pixels.fill(212,p+lo,p+hi+1);
        pixels[p+lo-1]=Math.max(pixels[p+lo-1],44+168*(lo-a));
        pixels[p+hi+1]=Math.max(pixels[p+hi+1],44+168*(b-hi));
      }
    }
  }
  nearest(x,y,index,r){
    let best=1e4,step=index;
    for(let i=index-r;i<=index+r;i++){
      let j=(i+this.n)%this.n;
      const d=(this.x[j]-x)**2+(this.y[j]-y)**2;
      if(d<best){ best=d; step=i; }
    }
    this.lastD=Math.sqrt(best);
    return step;
  }
}

class Trial {
  constructor(input=initialTrack,parameters={}){
    this.p=Object.assign({},defaults,parameters);
    let p=this.p;
    const SCALE=p.counts;
    this.countRate=n=>Math.round(n*10000/SCALE);
    this.map=new Course(input,p.width,p.reverse);
    this.runTime=0; this.tick=0; this.cameraTick=0; this.delay=Math.round(p.delay/5);
    this.x=this.map.x[0]+Math.sin(-this.map.startYaw)*p.offset*.001;
    this.y=this.map.y[0]+Math.cos(this.map.startYaw)*p.offset*.001;
    this.yaw=this.map.startYaw;
    this.progress=0; this.trueLaps=0;
    this.margin=1; this.minimum=1; this.lowAt=null; this.out=false;
    this.distanceL=0; this.distanceR=0;
    this.online=true; this.cover=false; this.done=false; this.stopReason='';
    this.events=[]; this.laps=[]; this.trace=[]; this.tail=[]; this.chart=[]; this.singleErrors=new Uint32Array(81); this.samples=0;
    this.lastApproved=0; this.prevSpeed=0; this.due=0; this.next=null;
    this.plant=createPlant({trackWidth:TRACK,enc2World:1,tau:p.tau*.001,tauYaw:.010,
      motorDt:.0025,vMaxEnc:4.5*.955,deadzoneL:225,deadzoneR:225,
      motorGainL:1+p.spread/100,motorGainR:1-p.spread/100});
    const wasm=this.wasm=new WebAssembly.Instance(firmware).exports;
    const ref=p.reference;
    const near=ref?.near??118,far=ref?.far??62;
    wasm.reset_car(65,p.kp,p.kd,p.slow,near,far);
    if (!wasm.roll_metre(SCALE)) throw Error('每米编码器计数需在 800–24000 之间。');
    if(ref && !wasm.profile(ref.wheelP,ref.wheelI,ref.feed,ref.biasL,ref.biasR,
        ref.pwmLimit,ref.center,ref.minContrast)) throw Error('记录中有不支持的参数。');
    this.auto=p.mode==='auto';
    const ceiling=Math.min(600,Math.floor(p.cap*SCALE/10000));
    this.initial=ref && !this.auto && ref.start===p.start && ref.counts===SCALE
      ?ref.raw:Math.round(p.start*SCALE/10000);
    if(this.auto) this.initial=Math.min(this.initial,Math.floor(350*SCALE/10000),ceiling);
    if(!wasm.set_speed(this.initial)) throw Error("当前速度超出固件范围。");
    this.values=new Int32Array(wasm.memory.buffer,wasm.data_ptr(),fields.length+75);
    this.gray=new Uint8Array(wasm.memory.buffer,wasm.image_ptr(),160*120);
    this.frames=Array.from({length:Math.ceil(this.delay/4)+2},()=>new Uint8Array(160*30));
    this.noise=new Int8Array(65536);
    let rng=makeRng(47);
    for(let k=0;k<this.noise.length;k++) this.noise[k]=Math.round(gaussian(rng)*3);
    this.projection=[];
    for(let y=0;y<120;y+=4){
      const span=Math.max(14,far+(near-far)*(y-36)/64);
      const depth=far<near?(near/span-1)/(near/far-1):(100-y)/64;
      this.projection.push([.18+.38*depth,p.width/span]);
    }
    // Run the same pre-launch image and standstill checks as the host plant.
    for(let k=0;k<this.delay+40;k++) this.frameStep();
    this.tick=0;
    this.measure();
    this.tracePoint();
    if(this.auto && p.rtt>850) this.finish("通信预检超时");
    else if(this.auto && !wasm.stage(ceiling,p.laps,1200))
      this.finish("未通过训练预检");
    else if(!wasm.launch()) this.finish("未通过起点检查");
    else this.event(this.auto?'已等待静止，模拟中键发车':'单圈模拟发车');
  }
  snapshot(){
    let out={};
    fields.forEach((key,i)=>out[key]=this.values[i]);
    return out;
  }
  event(text){ this.events.unshift({s:round(this.runTime),text}); }
  finish(reason){
    if(this.done) return;
    this.done=true; this.stopReason=reason;
    this.event(reason); this.tracePoint();
  }
  capture(target){
    let {map,p}=this, k=0, dt=this.tick*173, noise=this.noise;
    const c=Math.cos(this.yaw),s=Math.sin(this.yaw);
    const left=-80-(p.reference?.center??0), cols=map.cols, rows=map.rows, px=map.pixels;
    if(this.cover){ target.fill(23); return; }
    for(let r=0;r<30;r++){
      const a=this.projection[r],z=a[0],dx=-s*a[1]*PPM,dy=c*a[1]*PPM;
      let x=(this.x+c*z)*PPM+left*dx, y=(this.y+s*z)*PPM+left*dy;
      for(let col=0;col<160;col++,x+=dx,y+=dy){
        let u=x|0,v=y|0,value=44;
        if(x>=0 && y>=0 && u<cols-1 && v<rows-1){
          const b=v*cols+u, fu=x-u, fv=y-v;
          value=(px[b]+(px[b+1]-px[b])*fu)*(1-fv)+(px[b+cols]+(px[b+cols+1]-px[b+cols])*fu)*fv;
          if(p.shadow && (Math.abs(v-.52*rows)<.23*PPM || (u>.28*cols && u<.36*cols && v<rows*.5))) value*=.63;
        }
        const level=120+(value-128)*p.contrast/168+(col/160-.5)*22+(r/30-.5)*10+noise[(k+dt)&65535];
        target[k++]=clamp(level,0,255);
      }
    }
  }
  frameStep(){
    const t=this.cameraTick++,q=this.frames,d=t-this.delay;
    if(t%4===0) this.capture(q[(t/4)%q.length]);
    if(d>=0 && d%4===0){
      let src=q[(d/4)%q.length];
      for(let i=0;i<30;i++) this.gray.set(src.subarray(i*160,i*160+160),640*i);
      this.wasm.see();
    }
    this.wasm.step(Math.round(this.distanceL*this.p.counts),Math.round(this.distanceR*this.p.counts));
    this.tick++;
  }
  measure(){
    let m=this.map, q=this.progress=m.nearest(this.x,this.y,this.progress,5);
    let c=Math.cos(this.yaw),s=Math.sin(this.yaw),worst=-1;
    let px,py,h,side,front;
    // Local branch at the crossing, including tyre shoulders and both
    // estimated leading supports. No use of the simulator map for steering.
    for(let i=0;i<2;i++){
      const w=i?.052:TYRE,z=i?.125:0;
      const a=q+Math.round(z/m.ds);
      for(let sign=-1;sign<=1;sign+=2){
        let x=this.x+z*c-sign*w*s,y=this.y+z*s+sign*w*c,index=m.nearest(x,y,a,12);
        if(m.lastD>worst){
          worst=m.lastD;px=x;py=y;h=(index+m.n)%m.n;side=sign;front=i;
        }
      }
    }
    this.margin=m.width*.5-worst;
    if(this.margin<this.minimum){
      this.minimum=this.margin;
      const factor=.5*m.width/Math.max(1e-9,worst);
      this.lowAt={x:this.x,y:this.y,yaw:this.yaw,px,py,
        edgeX:m.x[h]+(px-m.x[h])*factor,edgeY:m.y[h]+(py-m.y[h])*factor,
        point:(side===-1?'左':'右')+(front?'前支点':'轮外缘'),
        along:round(((q+m.n)%m.n)*m.ds),s:round(this.runTime),
        velocity:Math.round(this.plant.vWorld*1000),
        gray:this.gray.slice(),values:this.values.slice()};

    }
    this.trueLaps=Math.max(0,Math.floor(q/m.n));
    if(this.margin<=0) this.out=true;
  }
  tracePoint(){
    const d=this.values;
    this.trace.push([round(this.runTime),round(this.x),round(this.y),round(this.plant.vWorld),
      d[3],d[9],d[10],Math.round(this.margin*1000),d[2],d[11],d[R.laps],d[R.speed],d[1]]);
  }
  step(){
    if(this.done) return;
    let {wasm:w,values:v,plant:a}=this;
    // Model the time between commands as seen by the board. A decision
    // based on a beat arrives one round trip later. No real BLE I/O.
    if(this.auto && this.online && this.tick>=this.due){
      let rtt=Math.round(this.p.rtt/5);
      if(this.next){
        let {gate,lap,speed}=this.next;
        this.next=null;
        if(gate===v[R.gates] && w.approve(lap,speed)){
          this.lastApproved=gate;
          this.event(gate%2?"确认提速，等待直道":"第二个出口重新确认，等待直道");
        }
      } else {
        w.heartbeat();
        if(v[R.proposal] && !v[R.finishing] && v[R.gates]>this.lastApproved &&
            !v[R.risk_ticks] && this.p.rtt<=800 && v[R.quality]>=55 && v[R.age_ms]<65){
          this.next={gate:v[R.gates],lap:v[R.laps],speed:v[R.proposal]};
        }
      }
      this.due=this.tick+(this.next?rtt:Math.max(68,rtt));
    }
    this.frameStep();
    if(v[0]===2){
      this.runTime+=DT;
      let s=a.step(v[9]*5,v[10]*5,DT);
      this.distanceL+=a.vL*DT; this.distanceR+=a.vR*DT;
      this.x+=Math.cos(this.yaw)*s.vWorld*DT;
      this.y+=Math.sin(this.yaw)*s.vWorld*DT;
      this.yaw+=s.omegaRad*DT*(1-this.p.slip*.01);
      this.measure();
      if(v[2]!==2){ this.singleErrors[Math.min(80,Math.abs(v[3]))]++; this.samples++; }
      if(this.tick%10===0){
        this.chart.push([a.vL*1000,a.vR*1000]);
        if(this.chart.length>200) this.chart.shift();
        this.tracePoint();
        this.tail.push([this.x,this.y]);
        if(this.tail.length>120) this.tail.shift();
      }
    }
    if(v[R.laps]>this.laps.length){
      let s=this.snapshot();
      this.laps.push({...s,physicalLaps:round(this.progress/this.map.n),at:round(this.runTime),minMargin:round(this.minimum)});
      this.event("第 "+s.laps+" 圈 · "+(s.lap_ticks/200).toFixed(2)+" s · "+(s.flags===32?"换速圈":verdicts[s.verdict]));
    }
    if(v[R.speed] && v[R.speed]!==this.prevSpeed){
      this.prevSpeed=v[R.speed]; this.event("目标 "+this.countRate(v[R.speed])+" mm/s");
    }
    if(this.out) this.finish("模拟轮缘越线");
    else if(v[0]===5 || (v[0]===0 && v[1])) this.finish(stops[v[1]]);
    else if(!this.auto && this.trueLaps) this.finish("已完成一圈");
    else if(this.tick>242000) this.finish("仿真超时");
  }
  advance(steps){ for(let i=0;i<steps && !this.done;i++) this.step(); }
  p95(){
    if(!this.samples) return null;
    let n=0;
    for(let i=0;i<=80;i++){
      n+=this.singleErrors[i];
      if(n*100>=this.samples*95) return i;
    }
  }
  compare(){
    const ref=this.p.reference;
    if(!ref || this.auto) return null;
    const complete=!!(this.trueLaps && this.done && !this.out && this.snapshot().phase===2);
    const matched=ref.raw===this.initial && ['kp','kd','slow','counts'].every(k=>this.p[k]===ref[k]);
    return {matched,complete,reference_s:ref.seconds,reference_m:ref.metres,
      reference_p95:ref.p95,model_m:round(this.map.length),model_p95:this.p95(),
      delta_s:complete?round(this.runTime-ref.seconds):null};
  }
  report(){
    const {gray,values,...point}=this.lowAt;
    return {source:"CarCheck virtual trial",parameters:this.p,reason:this.stopReason,
      closest:{...point,error_px:values[3],quality:values[11],pwm:[values[9],values[10]]},
      time_s:round(this.runTime),progress:round(this.progress/this.map.n),margin_mm:round(this.minimum*1000),
      session:this.snapshot(),laps:this.laps,events:this.events,
      ...(this.p.reference?{comparison:this.compare()}:{})};
  }
}
