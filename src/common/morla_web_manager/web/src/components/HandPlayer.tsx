import { useEffect, useMemo, useRef, useState } from 'react'

type Point = number[]
type Motion = {t:number[],index:number[],segment:number[],human:Point[][][],robot?:Point[][][]}
const home = {a:0,b:.86,z:1}
function draw(canvas:HTMLCanvasElement, data:Motion, frame:number, camera:typeof home, center:number[], size:number, human:boolean, robot:boolean) {
  const ctx=canvas.getContext('2d')!
  const w=canvas.clientWidth,h=canvas.clientHeight,d=window.devicePixelRatio||1
  if(canvas.width!==Math.round(w*d)||canvas.height!==Math.round(h*d)){canvas.width=w*d;canvas.height=h*d}
  ctx.setTransform(d,0,0,d,0,0)
  ctx.clearRect(0,0,w,h)
  const {a,b,z}=camera, scale=Math.min(w*.86,h*1.28)*z/size
  function project(p:Point){
    const [x,y,v]=p.map((n,i)=>n-center[i]),u=x*Math.sin(a)+y*Math.cos(a)
    return [w/2+scale*(x*Math.cos(a)-y*Math.sin(a)),h/2-scale*(u*Math.sin(b)+v*Math.cos(b)),v*Math.sin(b)-u*Math.cos(b)]
  }
  function line(p:Point,q:Point,color:string,width:number){
    ctx.beginPath();ctx.moveTo(p[0],p[1]);ctx.lineTo(q[0],q[1]);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke()
  }
  ctx.lineCap='round'
  const bones:{p:Point,q:Point,model:boolean,tip:boolean}[]=[]
  function chain(points:Point[],model:boolean){
    const pts=points.map(project)
    pts.slice(1).forEach((q,i)=>bones.push({p:pts[i],q,model,tip:i===pts.length-2}))
  }
  data.human[frame].forEach((pts,i)=>{
    if(human)for(let j=1;j<=17;j+=4)chain([pts[0],...pts.slice(j,j+4)],false)
    const p=project(pts[0])
    ctx.fillStyle='#d6e4f8';ctx.font='bold 13px system-ui';ctx.fillText(i?'R':'L',p[0]-5,p[1]+24)
  })
  if(robot)data.robot?.[frame].forEach(pts=>chain(pts,true))
  for(const {p,q,model,tip} of bones.sort((x,y)=>x.q[2]-y.q[2])){
    const c=model?'#4de3ca':'#ffb461'
    const radius=model?Math.min(7,Math.max(3,scale*.005)):2
    line(p,q,model?'#27776f':'#e6a362bb',2*radius)
    if(model)line(p,q,'#74cdbc',radius*.9)
    ctx.beginPath();ctx.arc(q[0],q[1],tip?5:radius,0,Math.PI*2);ctx.fillStyle=c;ctx.fill()
    ctx.lineWidth=1;ctx.strokeStyle='#101f30';ctx.stroke()
  }
}

function Player({data}:{data:Motion}){
  const ref=useRef<HTMLCanvasElement>(null)
  const [frame,seek]=useState(0),[playing,play]=useState(false),[speed,rate]=useState(1)
  const [cam,setCam]=useState(home),[human,setHuman]=useState(true),[robot,setRobot]=useState(true)
  const last=data.t.length-1
  const bounds=useMemo(()=>{
    const lo=[Infinity,Infinity,Infinity],hi=lo.map(n=>-n)
    for(const hands of data.human) for(const hand of hands) for(const p of hand)
      p.forEach((n,i)=>{lo[i]=Math.min(lo[i],n);hi[i]=Math.max(hi[i],n)})
    return {center:hi.map((n,i)=>(n+lo[i])/2),size:Math.max(.3,Math.hypot(...hi.map((n,i)=>n-lo[i])))}
  },[data])
  useEffect(()=>{
    const render=()=>draw(ref.current!,data,frame,cam,bounds.center,bounds.size,human,robot)
    const resize=new ResizeObserver(render);resize.observe(ref.current!); render()
    return ()=>resize.disconnect()
  },[frame,cam,bounds,human,robot,data])
  const pos=useRef(0)
  function jump(n:number){play(false);pos.current=Math.max(0,Math.min(last,n));seek(pos.current)}
  useEffect(()=>{
    if(!playing)return
    const start=performance.now(),offset=data.t[pos.current]
    let id=0
    function tick(now:number){
      const t=offset+(now-start)*speed/1000
      while(pos.current<last&&data.t[pos.current+1]<=t)pos.current++
      seek(pos.current)
      if(pos.current===last) play(false)
      else id=requestAnimationFrame(tick)
    }
    id=requestAnimationFrame(tick)
    return ()=>cancelAnimationFrame(id)
  },[playing,speed,data,last])
  return <>
    <div className="hl-stage">
      <canvas ref={ref} onPointerDown={e=>e.currentTarget.setPointerCapture(e.pointerId)}
        onPointerMove={e=>{if(e.currentTarget.hasPointerCapture(e.pointerId))setCam(c=>({...c,a:c.a+e.movementX*.01,b:c.b+e.movementY*.01}))}}/>
      <div className="hl-legend"><label><input type="checkbox" checked={human} onChange={e=>setHuman(e.target.checked)}/>人手</label>
      {data.robot&&<label><input type="checkbox" checked={robot} onChange={e=>setRobot(e.target.checked)}/>模型</label>}</div>
      <small>第 {data.segment[frame]+1} 段 · 帧 {data.index[frame]} / {data.index[last]}</small>
    </div>
    <input aria-label="时间轴" type="range" min={0} max={last} value={frame} onChange={e=>jump(+e.target.value)}/>
    <div className="hl-row">
      <button className="primary" onClick={()=>{if(frame===last)jump(0);play(!playing)}}>{playing?'暂停':'播放'}</button>
      <button title="上一帧" onClick={()=>jump(frame-1)}>‹</button><button title="下一帧" onClick={()=>jump(frame+1)}>›</button>
      <span>{data.t[frame].toFixed(2)} / {data.t[last].toFixed(2)} s</span>
      <select aria-label="播放速度" value={speed} onChange={e=>rate(+e.target.value)}>{[.25,.5,1,2].map(n=><option value={n} key={n}>{n}×</option>)}</select>
      <div style={{flex:1}}/>
      <button onClick={()=>setCam({...cam,z:Math.max(.25,cam.z/1.3)})}>−</button>
      <button onClick={()=>setCam({...cam,z:Math.min(10,cam.z*1.3)})}>＋</button>
      <button onClick={()=>setCam(home)}>复位</button>
    </div>
    <p>拖动旋转视角 · 按采集时间回放，断流处保留上一帧{last!==data.index[last]?' · 长片段已抽帧显示':''}</p>
  </>
}

export function HandPlayer({url}:{url:string}){
  const [data,set]=useState<Motion>(),[error,fail]=useState('')
  useEffect(()=>{
    const ctrl=new AbortController()
    const timer=setTimeout(()=>fetch(url,{signal:ctrl.signal}).then(async r=>{
      const payload=await r.json()
      if(!r.ok)throw Error(payload.detail)
      set(payload)
    }).catch(e=>{if(!ctrl.signal.aborted)fail(e.message)}),120)
    return ()=>{clearTimeout(timer);ctrl.abort()}
  },[url])
  return data?<Player data={data}/>:<div className="hl-wait">{error||'正在加载三维关节轨迹…'}</div>
}
