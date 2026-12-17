// Local route editor. The committed geometry remains untouched until Apply.
const metricDistance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
function lapLength(pts){
  return pts.reduce((s,p,i)=>s+metricDistance(p,pts[(i+1)%pts.length]),0);
}
function anchorsOf(pts){
  const len=lapLength(pts),n=clamp(Math.ceil(len/.42),12,130);
  let i=0,along=0,knots=[];
  for(let j=0;j<n;j++){
    const goal=j*len/n;
    while(i<pts.length){
      const a=pts[i],b=pts[(i+1)%pts.length],d=metricDistance(a,b);
      if(d>0 && goal<along+d){
        knots.push(a.map((x,k)=>x+(goal-along)*(b[k]-x)/d));
        break;
      }
      along+=d;i++;
    }
  }
  return knots;
}
// Periodic Hermite interpolation. Limit both tangents by the shorter
// adjacent chord so an isolated short bend cannot generate a large loop.
function smoothRoute(points){
  const n=points.length;
  if(n<3) return points;
  const tangent=points.map((p,i)=>{
    const a=points[(i+n-1)%n],b=points[(i+1)%n];
    const k=Math.min(metricDistance(a,p),metricDistance(p,b))/Math.max(.001,metricDistance(a,b));
    return a.map((x,j)=>(b[j]-x)*k);
  });
  const out=[];
  for(let i=0;i<n;i++){
    const j=(i+1)%n,a=points[i],b=points[j];
    const count=Math.max(4,Math.ceil(metricDistance(a,b)/.035));
    for(let k=0;k<count;k++){
      const t=k/count,q=1-t;
      out.push(a.map((x,h)=>x*q*q*(1+2*t)+b[h]*t*t*(1+2*q)+t*q*(q*tangent[i][h]-t*tangent[j][h])));
    }
  }
  return out;
}

function setupEditor(){
  const dialog=el("courseEditor"),canvas=el("plane"),meter=el("perimeter");
  let state,geo,adding,drag,undo=[],drawing,length;
  const remember=()=>{
    if(undo.length>=40) undo.shift();
    undo.push({state:{...state},adding,single:el('drawingSingle').checked});
  };
  function fitRoute(){
    const pts=state.exact||state.knots;
    const x=pts.map(p=>p[0]), y=pts.map(p=>p[1]);
    const xmin=Math.min(...x),xmax=Math.max(...x),ymin=Math.min(...y),ymax=Math.max(...y);
    state.view=pts.length?[(xmin+xmax)/2,(ymin+ymax)/2,Math.max(4,xmax-xmin+1.2),Math.max(4,ymax-ymin+1.2)]:[0,0,6.5,6.5];
  }
  function load(blank){
    const pts=blank?null:course.pts;
    state={knots:pts?(course.knots||anchorsOf(pts)):[],selected:pts?0:-1,exact:pts};
    adding=blank;drag=null;
    el('drawingSingle').checked=blank || !course.campus || params.mode==='single';
    fitRoute();paint();
  }
  function sync(){
    const n=state.knots.length,s=state.selected;
    put('editError','');
    for(const [id,enabled] of [['editMove',!adding],['editAdd',adding]]){
      el(id).classList.toggle('active',enabled);
      el(id).setAttribute('aria-pressed',String(enabled));
    }
    canvas.classList.toggle('add',adding);
    put('sketchHelp',adding?'沿行车方向点选中心线，至少 4 个点。新点插在选中点后，最后自动闭合。':'拖动圆点修改弯道。点选直道上的圆点，可将它设为起点。');
    el('deletePoint').disabled=s<0;
    el('makeStart').disabled=n<2 || s<1;
    el('editUndo').disabled=!undo.length;
    el('rescale').disabled=n<4 || length<.01;
    el('applyRoute').disabled=n<4;
    meter.value=length>0?length.toFixed(2):'';
  }
  function paint(){
    if(!dialog.open) return;
    const {knots,selected,view}=state;
    drawing=state.exact||smoothRoute(knots);
    length=lapLength(drawing);
    const {w,h,ctx:g}=fit(canvas);
    const scale=Math.max(1,Math.min((w-26)/view[2],(h-54)/view[3]));
    const ox=w/2-view[0]*scale,oy=h/2-view[1]*scale+11;
    geo={scale,ox,oy,w,h};
    g.fillStyle='#102b3a';g.fillRect(0,0,w,h);
    g.lineWidth=1;
    const grid=.5*scale;
    g.strokeStyle='#214353';
    for(let x=ox%grid;x<w;x+=grid) line(g,x,0,x,h);
    for(let y=oy%grid;y<h;y+=grid) line(g,0,y,w,y);
    g.save();g.translate(ox,oy);g.scale(scale,scale);
    if(drawing.length>=2){
      g.beginPath();g.moveTo(...drawing[0]);
      for(let i=1;i<drawing.length;i++) g.lineTo(...drawing[i]);
      if(drawing.length>=3) g.closePath();
      g.lineJoin=g.lineCap="round";g.lineWidth=params.width;g.strokeStyle='#f2f1e9';g.stroke();
      g.setLineDash([.075,.068]);g.lineWidth=1.4/scale;g.strokeStyle="#638e9c";g.stroke();g.setLineDash([]);
      const a=drawing[0],b=drawing[Math.min(4,drawing.length-1)];
      g.save();g.translate(...a);g.rotate(Math.atan2(b[1]-a[1],b[0]-a[0]));
      g.lineWidth=2.5/scale;g.strokeStyle='#f17f1f';line(g,0,-params.width*.48,0,params.width*.48);
      g.beginPath();g.moveTo(.155,-.065);g.lineTo(.24,0);g.lineTo(.155,.065);g.stroke();g.restore();
    }
    g.restore();
    const node=(i)=>{
      const p=knots[i],isSelected=i===selected;
      const x=ox+scale*p[0],y=oy+scale*p[1];
      g.beginPath();g.arc(x,y,isSelected?7:clamp(scale*.048,3,5),0,2*Math.PI);
      g.fillStyle=i===0?'#ff8c31':isSelected?'#bdf67f':'#007969';
      g.fill();g.strokeStyle=isSelected?'#112b39':'white';g.lineWidth=isSelected?2:1.25;g.stroke();
    };
    for(let i=0;i<knots.length;i++) if(i!==selected) node(i);
    if(selected>=0) node(selected);
    g.font='600 12px monospace';g.fillStyle='#e1eeee';
    g.fillText(length.toFixed(2)+' m   ·   '+knots.length+' 点',14,22);
    g.fillStyle='#bdf67f';g.textAlign="right";
    g.fillText('宽 '+Math.round(params.width*100)+' cm',w-14,22);g.textAlign="left";
    if(!knots.length){
      g.textAlign="center";g.font="600 15px system-ui";g.fillStyle='white';
      g.fillText("点击直道起点，依次添加弯道",w/2,h/2);
      g.textAlign="left";
    }
    sync();
  }
  function point(e){
    const rect=canvas.getBoundingClientRect(),g=geo;
    const snap=v=>el("editSnap").checked?Math.round(v*10)/10:v;
    return [snap((clamp(e.clientX-rect.left,12,g.w-12)-g.ox)/g.scale),
            snap((clamp(e.clientY-rect.top,36,g.h-12)-g.oy)/g.scale)];
  }
  function message(s){put('editError',s);}
  function validate(pts){
    const len=lapLength(pts);
    if(len<3.99999 || len>55.00001) throw Error('闭合周长需要在 4 至 55 m 之间。');
    if(pts.length>12000) throw Error('控制点过多，请删去重复点。');
    const spans=[0,1].map(j=>{const a=pts.map(p=>p[j]);return Math.max(...a)-Math.min(...a)+1.35;});
    if(Math.max(...spans)>15 || spans[0]*spans[1]>112) throw Error('场地过大，请缩短周长或调整路线。');
  }
  function scaleByLength(){
    const target=Number(meter.value);
    if(target<4 || target>55 || !length){message("请输入 4 至 55 m 的周长。");return false;}
    if(target===Number(length.toFixed(2)))return true;
    const k=target/length;
    const scalePoint=p=>p.map((x,i)=>state.view[i]+(x-state.view[i])*k);
    const exact=drawing.map(scalePoint);
    try{validate(exact);}catch(err){message(err.message);return false;}
    remember();
    state.knots=state.knots.map(scalePoint);state.exact=exact;
    fitRoute();paint();return true;
  }
  canvas.addEventListener('pointerdown',e=>{
    if(e.button!==0 || drag) return;
    let p=point(e),index=-1,d=e.pointerType==='mouse'?12:18;
    const rect=canvas.getBoundingClientRect();
    state.knots.forEach(([x,y],i)=>{
      const a=Math.hypot(x*geo.scale+geo.ox+rect.left-e.clientX,y*geo.scale+geo.oy+rect.top-e.clientY);
      if(a<d){d=a;index=i;}
    });
    const fresh=index<0;
    if(fresh){
      if(!adding){message('请拖动已有圆点，或切换到“添加点”。');return;}
      if(state.knots.length>=160){message('一条路线最多 160 个控制点。');return;}
      remember();index=state.selected+1;
      state.knots=state.knots.slice();state.knots.splice(index,0,p);
      state.exact=null;
    }
    state.selected=index;
    drag={id:e.pointerId,x:e.clientX,y:e.clientY,changed:fresh};
    canvas.setPointerCapture(e.pointerId);
    canvas.classList.add('dragging');paint();
  });
  canvas.addEventListener('pointermove',e=>{
    if(drag?.id!==e.pointerId) return;
    if(!drag.changed){
      if(Math.hypot(e.clientX-drag.x,e.clientY-drag.y)<3) return;
      remember();drag.changed=true;
    }
    state.knots=state.knots.slice();
    state.exact=null;state.knots[state.selected]=point(e);paint();
  });
  canvas.addEventListener("lostpointercapture",()=>{drag=null;canvas.classList.remove("dragging");});
  el("deletePoint").onclick=()=>{
    remember();state.exact=null;state.knots=state.knots.filter((p,i)=>i!==state.selected);
    state.selected=Math.min(state.selected,state.knots.length-1);
    if(!state.knots.length) adding=true;
    paint();
  };
  el("makeStart").onclick=()=>{
    remember();const n=state.selected;
    // A start change must not replace an imported centreline with its spline.
    if(state.exact){
      let p=state.knots[n],best=Infinity,chosen=0;
      const line=state.exact;
      for(let j=0;j<line.length;j++){
        const d=metricDistance(p,line[j]);
        if(d<best){best=d;chosen=j;}
      }
      state.exact=line.slice(chosen).concat(line.slice(0,chosen));
    }
    state.knots=state.knots.slice(n).concat(state.knots.slice(0,n));state.selected=0;paint();
  };
  el("editUndo").onclick=()=>{
    const previous=undo.pop();state=previous.state;adding=previous.adding;
    el('drawingSingle').checked=previous.single;paint();
  };
  el("editMove").onclick=()=>{adding=false;sync();};
  el("editAdd").onclick=()=>{adding=true;sync();};
  el("newDrawing").onclick=()=>{remember();load(true);};
  el("reloadRoute").onclick=()=>{remember();load(false);};
  el("rescale").onclick=scaleByLength;
  meter.onkeydown=e=>{if(e.key==="Enter"){e.preventDefault();scaleByLength();}};
  el("editTrack").onclick=()=>{
    run(false);undo=[];dialog.showModal();dialog.scrollTop=0;load(false);
  };
  el("cancelRoute").onclick=()=>dialog.close();
  el("applyRoute").onclick=()=>{
    const prev=course,mode=params.mode;
    try{
      if(!scaleByLength())return;
      validate(drawing);
      if(state.knots.some((p,i,a)=>metricDistance(p,a[(i+1)%a.length])<.08))
        throw Error('相邻控制点太近，请删去重复点或拉开到 8 cm 以上。');
      course=drawing===prev.pts?prev:{pts:drawing,knots:state.knots,campus:false};
      params.mode=el("drawingSingle").checked?"single":"auto";
      reset();dialog.close();el('name').scrollIntoView({behavior:'smooth'});
    }catch(err){course=prev;params.mode=mode;updateControls();message(err.message);}
  };
  window.addEventListener("resize",()=>{if(dialog.open)paint();});
}
setupEditor();
