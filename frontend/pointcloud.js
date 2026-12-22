// Binary XYZ + RGB produced by console/compute.py. All coordinates are mm.
function parseCloud(buffer) {
  const header = new TextDecoder().decode(buffer.slice(0, 2048)).split('end_header\n')[0];
  const size = header.length + 11;
  const n = Number(header.match(/element vertex (\d+)\n/)?.[1]);
  if (!header.startsWith('ply\nformat binary_little_endian 1.0\n') ||
      !header.endsWith(['float x','float y','float z','uchar red','uchar green','uchar blue']
        .map(x=>'property '+x+'\n').join('')) || !n || size+15*n!==buffer.byteLength)
    throw Error('点云为空、格式不符或下载不完整');
  const view=new DataView(buffer,size), points=new Float32Array(n*3), rgb=new Uint8Array(buffer,size);
  const axis=[[],[],[]], stride=Math.max(1,Math.floor(n/5000));
  for(let i=0;i<n;i++) for(let k=0;k<3;k++){
    const v=view.getFloat32(i*15+4*k,true);
    if(!Number.isFinite(v))throw Error('坐标无效');
    points[i*3+k]=v;
    if(i%stride===0)axis[k].push(v);
  }
  const bounds=axis.map(a=>{
    a.sort((a,b)=>a-b);
    return [a[Math.floor(a.length*.01)],a[Math.floor(a.length*.99)]];
  });
  return {n,points,rgb,bounds};
}
function cloudViewer(){
  const box=$('cloudPanel'), canvas=$('cloudCanvas'), ctx=canvas.getContext('2d');
  let cloud,request,frame,base,angle,tilt,zoom,dx,dy;
  const touches=new Map();
  function reset(){ angle=tilt=dx=dy=0; zoom=1; draw() }
  function draw(){
    cancelAnimationFrame(frame);
    frame=requestAnimationFrame(render);
  }
  function render(){
    if(!cloud||box.hidden||!canvas.clientWidth)return;
    const {n,points,rgb,bounds}=cloud;
    const ratio=Math.min(1.5,devicePixelRatio);
    const w=canvas.width=Math.round(canvas.clientWidth*ratio);
    const h=canvas.height=Math.round(canvas.clientHeight*ratio);
    const image=ctx.createImageData(w,h), pixels=image.data;
    const depth=new Float32Array(w*h).fill(Infinity);
    const [mx,my,mz]=bounds.map(([a,b])=>(a+b)*.5);
    const spans=bounds.map(([a,b])=>Math.max(1,b-a));
    const scale=.88*zoom*Math.min(w/spans[0],h/spans[1]);
    const ca=Math.cos(angle),sa=Math.sin(angle),ct=Math.cos(tilt),st=Math.sin(tilt);
    const step=touches.size?Math.ceil(n/90000):1;
    const color=$('cloudMode').value, dot=Number($('dot').value);
    for(let i=0;i<n;i+=step){
      const x=points[3*i]-mx,y=points[3*i+1]-my,z=points[3*i+2]-mz;
      const v=sa*x+ca*z, d=ct*v-st*y;
      const u=Math.round(w*(.5+dx)+scale*(ca*x-sa*z));
      const j=Math.round(h*(.5+dy)-scale*(ct*y+st*v));
      if(u<0||u>w-dot||j<0||j>h-dot)continue;
      const t=Math.min(1,Math.max(0,.5+z/spans[2]));
      const off=i*15+12;
      const r=color==='rgb'?rgb[off]:255*Math.max(0,1-1.6*t);
      const g=color==='rgb'?rgb[off+1]:130+115*(1-Math.abs(2*t-1));
      const b=color==='rgb'?rgb[off+2]:65+185*t;
      for(let a=0;a<dot;a++)for(let k=0;k<dot;k++){
        const p=(j+a)*w+u+k;
        if(depth[p]<=d)continue;
        depth[p]=d;
        pixels[p*4]=r; pixels[p*4+1]=g; pixels[p*4+2]=b; pixels[p*4+3]=255;
      }
    }
    ctx.putImageData(image,0,0);
  }
  function magnify(f){zoom=Math.min(30,Math.max(.05,zoom*f));draw()}
  canvas.onwheel=e=>{e.preventDefault();magnify(Math.exp(-e.deltaY*.0015))};
  canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);touches.set(e.pointerId,e)};
  canvas.oncontextmenu=e=>e.preventDefault();
  canvas.onpointermove=e=>{
    const old=touches.get(e.pointerId);
    if(!old)return;
    touches.set(e.pointerId,e);
    const x=(e.clientX-old.clientX)/canvas.clientWidth,y=(e.clientY-old.clientY)/canvas.clientHeight;
    if(touches.size===2){
      const other=[...touches.values()].find(v=>v!==e);
      const distance=p=>Math.max(1,Math.hypot(other.clientX-p.clientX,other.clientY-p.clientY));
      magnify(distance(e)/distance(old));
    }else if(e.shiftKey||e.buttons===2||$('pan').checked){dx+=x;dy+=y}
    else{angle+=x*4;tilt+=y*4}
    draw()
  };
  canvas.onlostpointercapture=canvas.onpointercancel=e=>{touches.delete(e.pointerId);draw()};
  canvas.ondblclick=$('homeView').onclick=reset;
  $('sideView').onclick=()=>{reset();angle=Math.PI/2};
  $('topView').onclick=()=>{reset();tilt=Math.PI/2};
  $('cloudMode').onchange=$('dot').oninput=draw;
  new ResizeObserver(draw).observe(canvas);
  function close(){
    request?.abort();cloud=null;touches.clear();canvas.width=1;box.hidden=true;
  }
  async function load(file){
    close();box.hidden=false;
    canvas.scrollIntoView({block:'center'});
    const current=request=new AbortController();
    const info=$('cloudInfo');
    info.textContent='正在加载点云…';
    try{
      const response=await fetch(base+file,{signal:current.signal});
      if(!response.ok)throw Error('无法读取 PLY · '+response.status);
      const bytes=await response.arrayBuffer();
      if(current!==request||current.signal.aborted)return;
      cloud=parseCloud(bytes);
      info.textContent=(file==='near.ply'?'近景':'完整')+' · '+cloud.n.toLocaleString()+' 点 · mm';
      reset();
    }catch(e){if(!current.signal.aborted)info.textContent=e.message}
  }
  $('showNear').onclick=()=>load('near.ply');
  $('showAll').onclick=()=>load('cloud.ply');
  $('hideCloud').onclick=close;
  return path=>{close();base=path;$('cloudButtons').hidden=!path}
}
const changeCloud=cloudViewer();
