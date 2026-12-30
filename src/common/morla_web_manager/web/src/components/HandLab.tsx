import { useEffect, useState } from 'react'
import { HandPlayer } from './HandPlayer'
import './hands.css'

const base='/api/v2/hands/'
type Job={kind?:string,output?:string,code?:number,running:boolean,stopping?:boolean,logs:string[]}
type Row={pair:string,relative_motion_rmse_mm:number,relative_absolute_rmse_mm:number,midpoint_motion_rmse_mm:number,fingertip_rmse_mm:number}
type Catalog={ready:boolean,clips:Record<string,{label:string,synthetic:boolean,source:string,quality:{paired_frames:number,segments:number,span_s:number,paired_fraction:number,p95_skew_ms:number,covered_s?:number}}>,results:Record<string,{rows:Row[],modified:number,synthetic:boolean}>,axes:string[],batches:string[]}
const empty:Catalog={ready:true,clips:{},results:{},axes:[],batches:[]}
async function request(path:string,body?:object){
  const res=await fetch(base+path,body?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}:{cache:'no-store'})
  const data=await res.json()
  if(!res.ok)throw Error(data.detail||'请求失败')
  return data
}
const file=(key:string,name:string)=>base+'file/'+name+'?key='+encodeURIComponent(key)
const parent=(s:string)=>s.split('/').slice(0,-1).join('/')
const fmt=(x:number)=>x?.toFixed(2)??'—'
export function HandLab(){
  const [cat,setCat]=useState(empty),[job,setJob]=useState<Job>({running:false,logs:[]})
  const [busy,setBusy]=useState(false),[err,fail]=useState(''),[kind,mode]=useState('pilot')
  const [source,connect]=useState('udp'),[port,changePort]=useState(9000),[duration,durationSet]=useState(15)
  const [side,setSide]=useState(''),[label,setLabel]=useState(''),[input,pick]=useState(''),[axes,cal]=useState('')
  const [pairs,choose]=useState(['XX','GG']),[result,select]=useState(''),[pair,show]=useState(''),[tab,view]=useState('motion')
  const clip=cat.clips[input],q=clip?.quality,r=cat.results[result]
  const selected=r?.rows.find(row=>row.pair===pair)?.pair||r?.rows[0].pair
  const results=Object.keys(cat.results).sort((a,b)=>cat.results[b].modified-cat.results[a].modified)
  const paths=[...cat.batches,...Object.keys(cat.clips)].sort().reverse()
  const locked=busy||job.running
  function changeInput(s:string,c=cat){
    pick(s)
    const folder=s.includes('/clips/')?parent(parent(s)):parent(s)
    const match=folder+'/axes.json'
    cal(c.axes.includes(match)?match:'')
  }
  async function refresh(done?:Job){
    const c:Catalog=await request('catalog')
    setCat(c)
    const output=done?.output||''
    const found=Object.keys(c.results).filter(x=>x===output||parent(x)===output).sort()
    if(done?.kind==='evaluate'&&found.length){select(found[0]);view('motion');show('')}
    if(done?.kind==='calibrate'&&c.axes.includes(output))cal(output)
    if(c.clips[output]||c.batches.includes(output+'/clips')){
      changeInput(c.clips[output]?output:output+'/clips',c);view('raw')
    }
  }
  useEffect(()=>{
    let active=true,timer=0,previous=''
    async function poll(){
      try{
        const j:Job=await request('job')
        if(!active)return
        setJob(j)
        const id=String(j.output)+String(j.running)
        if(id!==previous){
          await refresh(!j.running&&j.output&&j.code===0?j:undefined)
          previous=id
        }
      }catch(e){if(active)fail(String(e))}
      if(active)timer=window.setTimeout(poll,750)
    }
    void poll()
    return ()=>{active=false;clearTimeout(timer)}
  },[])
  useEffect(()=>{
    if((!input||!paths.includes(input))&&paths.length)changeInput(cat.batches[cat.batches.length-1]??paths[0])
    if((!result||!cat.results[result])&&results.length)select(results[0])
  },[cat])
  async function run(action:string){
    setBusy(true);fail('')
    try{
      if(action==='refresh')await refresh()
      else if(action==='stop')setJob(await request('stop',{}))
      else setJob(await request('start',{kind:action,source:source==='wifi'?'tcp':source,wireless:source==='wifi',port,duration,label,side,input,axes,pairs}))
    }catch(e){fail(String(e))}finally{setBusy(false)}
  }
  const rawKey=clip?input:paths.filter(k=>k.startsWith(input+'/')).sort()[0]
  const raw=tab==='raw'||!r
  const url=base+'motion?key='+encodeURIComponent(raw?rawKey:result)+'&pair='+(raw?'raw':selected)
  const cue=[...job.logs].reverse().find(x=>/^(准备|开始) ·/.test(x))
  const message=job.logs[job.logs.length-1]
  return <div className="hl">
    <header><div><h2>双手实验 <small>Quest 3　/　XHand　/　Gaia Hand 20</small></h2><p>只读采集与离线运动学分析 · 不向机器人发送指令</p></div><button onClick={()=>run('refresh')}>刷新数据</button></header>
    {!cat.ready&&<p className="hl-warning">请检查服务端 MORLA_WS 与 MORLA_BIMANUAL_PYTHON，默认使用项目 .venv/bin/python</p>}
    {err&&<div role="alert" className="hl-warning">{err}</div>}
    {job.output&&<div className={'hl-progress '+(job.code?'hl-warning':'')}>
      <div className="hl-row"><b>{job.running?(job.stopping?'正在结束':'任务运行中'):job.code?'任务未完成':'已完成'}</b><span>{job.output}</span>
      {job.running&&<button disabled={job.stopping||busy} onClick={()=>run('stop')}>{['record','pilot'].includes(job.kind||'')?'结束并保存':'停止任务'}</button>}</div>
      {job.running&&cue&&<h3>{cue}</h3>}
      <details><summary>{message||'正在启动…'}</summary><pre>{job.logs.join('\n')}</pre></details>
    </div>}
    <div className="hl-grid"><div>
      <section><h3>01　采集双手运动</h3>
        <div className="hl-switch">{[['pilot','引导采集'],['record','单段录制'],['demo','合成演示']].map(([k,n])=><button key={k} aria-pressed={kind===k} onClick={()=>mode(k)}>{n}</button>)}</div>
        {kind==='demo'?<p>生成 60 帧合成动作，无需头显。仅用于验证流程。</p>:<>
        <div className="hl-row"><label>输入方式<select value={source} onChange={e=>{connect(e.target.value);changePort(e.target.value==='udp'?9000:8000)}}>
          <option value="udp">UDP 直连</option><option value="tcp">USB / TCP</option><option value="wifi">无线 TCP</option><option value="ros2">ROS 2 旁听</option></select></label>
          {source!=='ros2'&&<label>端口<input type="number" value={port} onChange={e=>changePort(+e.target.value)}/></label>}
          <label>每段秒数<input type="number" min="2" max="120" value={duration} onChange={e=>durationSet(+e.target.value)}/></label></div>
        {kind==='record'?<div className="hl-row"><label>片段名称<input value={label} maxLength={60} onChange={e=>setLabel(e.target.value)} placeholder="自动命名"/></label>
          <label>静止侧<select value={side} onChange={e=>setSide(e.target.value)}><option value="">无</option><option value="left">左手</option><option value="right">右手</option></select></label></div>:
          <p>共 {30+duration*4} 秒，自动标定并切片。依次张掌、慢捏、平移靠拢、左手静止、右手静止。每项提前 5 秒提示。</p>}
        <p>{source==='ros2'?'需要已发布双侧 v3 teleop_events 的 ROS 2 接收节点。':source==='tcp'?'使用已配置 ADB 反向端口的 USB 连接。':'XR 位姿主机填 Web 服务电脑的局域网 IP。'} 选择标准输入和双侧，关闭 IOBT 与视频接收。点击采集后开启位姿发送。</p></>}
        <button className="primary wide" disabled={locked} onClick={()=>run(kind)}>{kind==='demo'?'生成演示数据':'开始采集'}</button>
      </section>
      <section><h3>02　离线评估</h3>
        <label>录制文件或整组动作<select value={input} onChange={e=>{changeInput(e.target.value);view('raw')}}>
          {!paths.length&&<option>暂无录制</option>}{paths.map(k=><option key={k} value={k}>{cat.clips[k]?cat.clips[k].label+' · '+k:'整组 · '+k}</option>)}</select></label>
        {q&&<p>{clip.synthetic?'合成演示':clip.source} · {q.paired_frames} 帧 · {fmt(q.span_s)} s · {q.segments} 段<br/>{q.covered_s!=null&&<>连续时长合计 {fmt(q.covered_s)} s · </>}配对 {(q.paired_fraction*100).toFixed(1)}% · P95 时差 {fmt(q.p95_skew_ms)} ms　<a href={file(input,'raw.npz')}>下载原始数据</a></p>}
        {q&&(q.segments>1||q.paired_fraction<.9)&&<p className="hl-warning">存在断流或漏配，请检查原始运动。</p>}
        <label>固定掌轴<select value={axes} onChange={e=>cal(e.target.value)}><option value="">默认掌轴 · 调试用</option>{cat.axes.map(k=><option key={k}>{k}</option>)}</select></label>
        <button disabled={locked||!clip} onClick={()=>run('calibrate')}>用所选张掌片段建立标定</button>
        <p>首字母为左手 · X 为 XHand，G 为 Gaia</p>
        <div className="hl-switch">{['XX','GG','XG','GX'].map(p=><button aria-pressed={pairs.includes(p)} key={p} onClick={()=>choose(pairs.includes(p)?pairs.filter(x=>x!==p):[...pairs,p])}>{p}</button>)}</div>
        <button className="primary wide" disabled={locked||!input||!pairs.length} onClick={()=>run('evaluate')}>评估 {pairs.length} 种组合</button>
      </section>
    </div><section>
      <h3>03　运动回放与结果</h3>
      <div className="hl-switch">{[['raw','原始人手'],['motion','配对回放'],['report','误差报告']].map(([id,n])=><button key={id} disabled={id==='raw'?!rawKey:!r} aria-pressed={raw?id==='raw':tab===id} onClick={()=>view(id)}>{n}</button>)}</div>
      {raw?<p>{rawKey||'先采集一段动作，或生成演示数据。'}</p>:<>
        <label>评估结果<select value={result} onChange={e=>{select(e.target.value);show('')}}>{results.map(k=><option key={k} value={k}>{cat.results[k].synthetic?'合成 · ':''}{k}</option>)}</select></label>
        <div className="hl-row">{r.rows.map(row=><button key={row.pair} aria-pressed={selected===row.pair} onClick={()=>{show(row.pair);view('motion')}}>{row.pair}</button>)}
        <a href={file(result,'summary.csv')}>汇总 CSV</a><a href={file(result,'frames.csv')}>逐帧 CSV</a><a href={file(result,'result.npz')}>轨迹 NPZ</a><a target="_blank" rel="noreferrer" href={file(result,'curves.png')}>曲线图</a>
        {parent(result)&&<a href={file(parent(result),'clips.csv')}>整组 CSV</a>}</div></>}
      {!raw&&tab==='report'?<iframe title="误差报告" sandbox="allow-scripts allow-downloads" src={file(result,'report.html')}/>:(!raw||rawKey)&&<HandPlayer key={url} url={url}/>}
      {!raw&&<><div style={{overflowX:'auto'}}><table><thead><tr><th>组合</th><th>相对运动</th><th>相对向量</th><th>中点运动</th><th>十指尖</th></tr></thead><tbody>{r.rows.map(row=><tr key={row.pair} className={row.pair===selected?'chosen':''}><td>{row.pair}</td>
      {[row.relative_motion_rmse_mm,row.relative_absolute_rmse_mm,row.midpoint_motion_rmse_mm,row.fingertip_rmse_mm].map((x,i)=><td key={i}>{fmt(x)}</td>)}</tr>)}</tbody></table></div>
      <p>均方根误差 · mm　默认使用人体腕姿。指尖来自模型正运动学，无法推断实机跟踪精度或抓取成功率。</p></>}
    </section></div>
  </div>
}
