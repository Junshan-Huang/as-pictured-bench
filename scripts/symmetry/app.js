import * as T from 'three'
import { GLTFLoader } from './three/examples/jsm/loaders/GLTFLoader.js'

const $ = id => document.getElementById(id)
const all = sel => [...document.querySelectorAll(sel)]
const axes = ['x','y','z']
const colors = ['#d44f55','#0c956f','#5863df']
const deg = n => n * Math.PI / 180
const label = a => a === 'free' ? '任意' : a ? a+'°' : '无'
const describe = rules => rules.map(r=>r.axis.toUpperCase()+' '+label(r.angle_deg)).join(' · ') || '无对称性'
const statusName = {confirmed:'已确认', later:'稍后再看', todo:'待确认'}
const seq = i => String(i+1).padStart(2,'0')
function button(text, action, className=''){
  const b = document.createElement('button')
  b.textContent=text; b.className=className; b.onclick=action
  return b
}
async function api(path, data){
  const r = await fetch('/api/'+path,data ? {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)} : {})
  const obj=await r.json()
  if(!r.ok) throw Error(obj.error || r.statusText)
  return obj
}
function fail(e){ $('fatal').hidden=false; $('fatal').textContent=e.message || String(e) }
window.addEventListener('unhandledrejection',e=>fail(e.reason))

// Both views use the same orthographic scale, local axes and camera direction.
class Stage {
  constructor(){
    this.renderer=new T.WebGLRenderer({canvas:$('canvas'),alpha:true,antialias:true})
    this.renderer.autoClear=false
    this.renderer.setClearColor(0,0)
    this.camera=new T.OrthographicCamera(-1,1,1,-1,.01,100)
    this.camera.up.set(0,0,1)
    this.scene=new T.Scene()
    this.pivot=new T.Group()
    const sky=new T.HemisphereLight(0xffffff,0xe5e7f9,1.65)
    const key=new T.DirectionalLight(0xfff9ed,1.65)
    key.position.set(3,-4,6)
    const rim=new T.DirectionalLight(0xeaf0ff,1.25)
    rim.position.set(-4,2,3)
    this.scene.add(sky,key,rim,this.pivot)
    this.loader=new GLTFLoader()
    this.zoom=1
    const el=$('canvas')
    let drag
    el.onpointerdown=e=>{
      el.setPointerCapture(e.pointerId)
      drag={x:e.clientX,y:e.clientY}
    }
    el.onlostpointercapture=()=>drag=null
    el.onpointermove=e=>{
      if(!drag)return
      this.az-=(e.clientX-drag.x)*.012
      this.el=T.MathUtils.clamp(this.el+(e.clientY-drag.y)*.012,-1.5707,1.5707)
      drag={x:e.clientX,y:e.clientY}
      all('#camera button').forEach(b=>b.classList.remove('active'))
      this.draw()
    }
    el.onwheel=e=>{
      e.preventDefault()
      this.zoom=T.MathUtils.clamp(this.zoom*Math.exp(-e.deltaY*.0017),.45,4)
      this.draw()
    }
    el.ondblclick=()=>this.view('auto')
    new ResizeObserver(()=>this.draw()).observe(el)
    all('#camera button').forEach(b=>b.onclick=()=>this.view(b.dataset.angle))
    $('reset').onclick=()=>this.view('auto')
  }
  view(mode){
    const [x,y,z]=this.size
    const tilt=z>Math.max(x,y)*.52 ? 22 : 58
    const [az,el]={auto:[-23,tilt],top:[0,89.99],front:[0,0],side:[90,0]}[mode]
    this.az=deg(az); this.el=deg(el); this.zoom=1
    all('#camera button').forEach(b=>b.classList.toggle('active',b.dataset.angle===mode))
    this.draw()
  }
  dispose(obj){
    obj?.traverse(n=>{
      if(!n.isMesh)return
      n.geometry.dispose()
      for(const m of [n.material].flat()){
        for(const v of Object.values(m))if(v?.isTexture){v.source.data?.close?.();v.dispose()}
        m.dispose()
      }
    })
  }
  async load(asset){
    const obj=(await this.loader.loadAsync('/'+asset.mesh)).scene
    if(current!==asset){this.dispose(obj);return}
    this.dispose(this.pivot.children[0]);this.pivot.clear()
    const box=new T.Box3().setFromObject(obj,true)
    this.size=box.getSize(new T.Vector3()).toArray()
    // Stable-frame origins can be on the table. Keep both silhouettes centred
    // when comparing orientations, even when the user rolls a pen about Y.
    obj.position.sub(box.getCenter(new T.Vector3()))
    this.span=Math.hypot(...this.size)
    if(this.size.some((v,i)=>Math.abs(v-asset.bounds[1][i]+asset.bounds[0][i])>1e-5))
      throw Error('显示模型坐标与评分坐标不一致')
    this.pivot.add(obj)
    $('size').textContent=this.size.map(v=>Math.round(v*1000)).join(' × ')+' mm'
    this.view('auto')
  }
  draw(){
    if(!this.pivot.children.length)return
    const el=$('viewport'), w=el.clientWidth, h=el.clientHeight
    if(!w||!h)return
    const r=this.renderer,c=this.camera
    const ratio=Math.min(2,devicePixelRatio)
    if(r.domElement.width!==Math.floor(w*ratio)||r.domElement.height!==Math.floor(h*ratio)){
      r.setPixelRatio(ratio);r.setSize(w,h,false)
    }
    const dir=new T.Vector3(Math.sin(this.az)*Math.cos(this.el),-Math.cos(this.az)*Math.cos(this.el),Math.sin(this.el))
    const q=new T.Quaternion().setFromAxisAngle(new T.Vector3().setComponent(axes.indexOf(axis),1),deg(angle))
    const span=this.span*1.1/this.zoom
    const half=span/2/Math.min(w/2,Math.max(100,h-64))
    c.left=-w/2*half;c.right=-c.left;c.top=h*half;c.bottom=-c.top
    c.position.copy(dir).multiplyScalar(3)
    c.lookAt(0,0,0); c.updateProjectionMatrix()
    r.setScissorTest(true)
    for(let i=0;i<2;i++){
      if(i&&!blink)this.pivot.quaternion.copy(q)
      else this.pivot.quaternion.identity()
      r.setViewport(i*w/2,0,w/2,h)
      r.setScissor(i*w/2,0,w/2,h)
      r.clear();r.render(this.scene,c)
    }
    r.setScissorTest(false)
    const inv=c.quaternion.clone().invert()
    $('compass').innerHTML=axes.map((a,i)=>{
      const p=new T.Vector3().setComponent(i,1).applyQuaternion(inv)
      const x=48+30*p.x,y=48-30*p.y
      return '<g stroke="'+colors[i]+'" stroke-width="'+(axis===a?3:1.6)+'"><line x1="48" x2="'+x+'" y1="48" y2="'+y+'"/></g>'+
        '<text font-size="14" font-weight="700" fill="'+colors[i]+'" x="'+(48+41*p.x)+'" y="'+(53-41*p.y)+'" text-anchor="middle">'+a.toUpperCase()+'</text>'
    }).join('')
  }
}

let assets, reviews, stage, current, rules, filter='all', axis='z', angle=180
let dirty=false, valid=false, busy=false, loaded=false, blink=false, expanded=false
let revision=0, timer, anim=0, request=0
const state = a=> reviews[a.key]?.status || 'todo'
function matching(){
  const text=$('search').value.toLowerCase().trim()
  return assets.filter(a=>(!$('scene').value||a.refs.some(r=>r.scene===$('scene').value)) &&
    (filter==='all'||state(a)===filter) &&
    [a.title,a.key,...a.refs.flatMap(r=>[r.slot,r.scene])].join(' ').toLowerCase().includes(text))
}
function list(focus=false){
  const n=assets.filter(a=>state(a)==='confirmed').length
  $('count').textContent=n+' / '+assets.length+' 已确认'
  $('track').style.setProperty('--progress',100*n/assets.length+'%')
  $('export').disabled=n!==assets.length || dirty
  $('backup').href='/annotations.json'
  const nav=$('assets')
  const visible=matching()
  nav.replaceChildren()
  let last=''
  for(const a of visible){
    const ref=a.refs[0], scene=ref.scene
    if(last!==scene){
      const block=document.createElement('div');block.className='group'
      const inScene=assets.filter(v=>v.refs[0].scene===scene)
      block.innerHTML='<b>'+scene+'</b><span>'+inScene.filter(v=>state(v)==='confirmed').length+' / '+inScene.length+'</span>'
      nav.append(block);last=scene
    }
    const row=button('',()=>navigate(a),'asset'+(a===current?' active':''))
    row.title=a.key
    const st=state(a)
    row.innerHTML='<div class="thumb"></div><div><b></b><small></small></div><span class="mark '+st+'">'+({todo:'○',later:'◷',confirmed:'✓'}[st])+'</span>'
    row.querySelector('b').textContent=a.title
    row.querySelector('small').textContent=describe(reviews[a.key]?.rules||a.initial)+(a.refs.length>1?' · ×'+a.refs.length:'')
    const [[x,y],[u,v]]=ref.rect
    const side=Math.max((u-x)*16/9,v-y)*1.25
    const thumb=row.querySelector('.thumb')
    thumb.style.backgroundImage='url(/'+scene+'.png)'
    thumb.style.backgroundSize=(43*16/9/side)+'px '+43/side+'px'
    thumb.style.backgroundPosition=(21.5-43*(x+u)*8/9/side)+'px '+(21.5-43*(y+v)/2/side)+'px'
    nav.append(row)
  }
  if(!visible.length)nav.textContent='当前筛选下没有资产'
  if(focus)nav.querySelector('.active')?.scrollIntoView({block:'nearest',inline:'nearest'})
  $('inventoryFoot').textContent='共 '+assets.length+' 个资产 · '+assets.reduce((s,a)=>s+a.refs.length,0)+' 件物体'
  all('#tabs button').forEach(b=>b.classList.toggle('active',b.dataset.filter===filter))
}
function photo(id,scene){
  const box=$(id)
  box.querySelector('img').src='/'+scene+'.png'
  box.querySelectorAll('i').forEach(e=>e.remove())
  for(const r of current.refs.filter(r=>r.scene===scene)){
    const [[x,y],[u,v]]=r.rect
    const mark=document.createElement('i')
    mark.style.cssText='left:'+100*x+'%;top:'+100*y+'%;width:'+100*(u-x)+'%;height:'+100*(v-y)+'%'
    box.append(mark)
  }
}
function context(scene){
  const n=current.refs.length
  $('sceneTag').textContent=scene+' · '+n+' 件'
  $('sceneTag').onclick=$('photo').onclick=()=>{
    $('detailName').textContent=current.title+' · '+scene+' · '+current.refs.map(r=>r.slot).join(' / ')
    photo('large',scene)
    $('detail').showModal()
  }
  photo('photo',scene)
}
function availability(){
  $('play').disabled=!loaded || !valid
  $('later').disabled=busy || !loaded || !valid
  $('confirm').disabled=$('later').disabled || (!$('full').hidden && !$('accept').checked)
}
function change(){
  dirty=true
  $('export').disabled=true
  $('status').textContent='未保存'
  $('status').className='tag later'
  $('saveStatus').textContent='确认或稍后再看时保存到服务器'
}
function matrix(){
  const root=$('matrix')
  root.replaceChildren()
  for(const a of ['z','y','x']){
    const line=document.createElement('div');line.className='axis-row'
    line.innerHTML='<b class="'+a+'">'+a.toUpperCase()+'</b>'
    const value=rules.find(r=>r.axis===a)?.angle_deg||0
    for(const v of [0,180,120,90,60,'free']){
      if(!expanded && [120,60].includes(v) && value!==v)continue
      const b=button(label(v),()=>{
        if(busy)return
        rules=rules.filter(r=>r.axis!==a)
        if(v)rules.push({axis:a,angle_deg:v})
        $('accept').checked=false
        change();matrix();preview(a,v==='free'?45:v||180)
      },(value===v?'selected ':'')+(v===0?'none':''))
      b.setAttribute('aria-pressed',value===v)
      b.title=a.toUpperCase()+' 轴 · '+label(v)
      line.append(b)
    }
    root.append(line)
  }
  $('more').textContent=expanded?'收起角度 −':'更多角度 ＋'
}
async function validate(stamp){
  try{
    const out=await api('check',{rules,preview:[axis,angle]})
    if(stamp!==request)return
    valid=true
    $('full').hidden=!out.full
    $('verdict').className=out.full?'warn':''
    const explain=out.full?'此组合会消除所有旋转误差。':rules.length?'旋转可重复、可组合。试转只影响预览。':'所有非零旋转都将计入角度误差。'
    $('verdict').innerHTML='<b>'+out.label+'</b><small>'+explain+'</small>'
    $('result').className=out.error===0?'yes':''
    $('result').textContent=(out.error===0?'✓ 等价':'不等价')+' · 角误差 '+Number(out.error.toFixed(2))+'°'
  }catch(e){
    if(stamp!==request)return
    valid=false
    $('result').textContent='无法校验'
    $('verdict').textContent=e.message
    $('verdict').className='warn'
  }
  availability()
}
function angleUI(){
  $('candidate').textContent=blink?'对照原始朝向':axis.toUpperCase()+' 轴 · '+angle+'°'
  $('degrees').value=angle
  $('degree').textContent=angle+'°'
  all('#quick button').forEach(b=>b.classList.toggle('active',Number(b.value)===angle))
  all('#axes button').forEach(b=>b.classList.toggle('active',b.dataset.axis===axis))
  stage.draw()
}
function preview(a, value){
  cancelAnimationFrame(anim);anim=0;$('play').textContent='▶'
  axis=a;angle=value;angleUI()
  valid=false;availability()
  $('result').textContent='校验中…'
  clearTimeout(timer)
  const stamp=++request
  timer=setTimeout(()=>validate(stamp),60)
}
function play(){
  if(anim){preview(axis,angle);return}
  clearTimeout(timer);request++
  $('play').textContent='Ⅱ'
  $('result').className='';$('result').textContent='暂停查看角误差'
  const start=performance.now(),initial=angle
  function frame(t){
    angle=(initial+Math.round((t-start)*.055))%360
    angleUI();anim=requestAnimationFrame(frame)
  }
  anim=requestAnimationFrame(frame)
}
function fresh(){
  matrix()
  const r=rules[0]
  preview(r?.axis||'z',r?.angle_deg==='free'?45:r?.angle_deg||180)
}
async function navigate(a,force=false){
  if(!a || busy || (current===a&&!force))return
  if(dirty&&!confirm('此资产有未保存的修改。放弃修改并切换？'))return
  current=a;dirty=false;loaded=false;blink=false
  const row=reviews[a.key]
  revision=row?.revision||0
  rules=structuredClone(row?.rules||a.initial)
  expanded=rules.some(r=>[120,60].includes(r.angle_deg))
  $('note').value=row?.note||''
  $('accept').checked=false
  $('full').hidden=true
  $('title').textContent=a.title
  $('key').textContent=a.key;$('key').title=a.key
  $('status').textContent=statusName[state(a)];$('status').className='tag '+state(a)
  $('initial').textContent='初始规则 · '+describe(a.initial)+(a.native_free?'（数据集内置）':'')
  $('index').textContent=seq(assets.indexOf(a))+' / '+assets.length
  $('saveStatus').className=''
  $('saveStatus').textContent=row?'已保存 · 可重新确认':'Enter 确认　S 稍后　← → 切换'
  $('loading').hidden=false;$('loading').textContent='正在载入三维模型…'
  $('fields').scrollTop=0
  context(a.refs[0].scene);list(true);fresh()
  try{
    await stage.load(a)
    if(current!==a)return
    $('loading').hidden=true;loaded=true;availability()
  }catch(e){
    if(current===a)$('loading').textContent='模型加载失败 · '+e.message
  }
}
function advance(step){
  const v=matching()
  if(!v.length)return
  const i=v.indexOf(current)
  navigate(v[i<0?0:(i+step+v.length)%v.length])
}
async function save(status){
  if(!valid||!loaded||busy || (status==='confirmed' && $('confirm').disabled))return
  if(anim)preview(axis,angle)
  const before=matching(), ix=before.indexOf(current), savedTitle=current.title
  busy=true;availability()
  $('review').inert=true
  $('saveStatus').textContent='正在保存…'
  try{
    reviews[current.key]=await api('save',{key:current.key,rules,status,note:$('note').value,revision,accept_full:$('accept').checked})
  }catch(e){
    $('saveStatus').textContent='保存失败 · '+e.message;$('saveStatus').className='bad'
    return
  }finally{
    busy=false;$('review').inert=false;availability()
  }
  dirty=false
  const done=assets.every(a=>state(a)==='confirmed')
  const order=[...before.slice(ix+1),...before.slice(0,Math.max(ix,0))].filter(a=>a!==current)
  let next=order.find(a=>state(a)==='todo') || order.find(a=>state(a)==='later')
  if(!next&&!done){
    next=assets.find(a=>state(a)==='todo')||assets.find(a=>state(a)==='later')
    if(!matching().includes(next)){filter='all';$('scene').value='';$('search').value=''}
  }
  if(done||!next||next===current){
    await navigate(current,true)
    if(done)$('finish').showModal()
  }else{
    navigate(next)
    $('saveStatus').textContent='✓ '+savedTitle+' 已保存'
  }
}
function compare(on){blink=on;angleUI()}
async function start(){
  const data=await api('catalog')
  assets=data.assets;reviews=data.reviews
  if(!$('canvas').getContext('webgl2',{alpha:true,antialias:true}))
    throw Error('需要 WebGL 2 才能预览模型。请在浏览器开启硬件加速后重新打开。')
  stage=new Stage()
  for(const s of new Set(assets.flatMap(a=>a.refs.map(r=>r.scene))))$('scene').add(new Option(s,s))
  $('scene').onchange=()=>{list();if(!matching().includes(current))navigate(matching()[0])}
  $('search').oninput=()=>list()
  all('#tabs button').forEach(b=>b.onclick=()=>{filter=b.dataset.filter;list();if(!matching().includes(current))navigate(matching()[0])})
  $('prev').onclick=()=>advance(-1);$('next').onclick=()=>advance(1)
  $('play').onclick=play
  $('degrees').oninput=e=>preview(axis,Number(e.target.value))
  for(const n of [0,45,60,90,120,180,270]){
    const b=button(n+'°',()=>preview(axis,n));b.value=n;$('quick').append(b)
  }
  all('#axes button').forEach(b=>b.onclick=()=>preview(b.dataset.axis,angle))
  $('strict').onclick=()=>{rules=[];$('accept').checked=false;change();fresh()}
  $('restore').onclick=()=>{rules=structuredClone(current.initial);$('accept').checked=false;change();fresh()}
  $('more').onclick=()=>{expanded=!expanded;matrix()}
  $('note').oninput=change
  $('accept').onchange=availability
  $('confirm').onclick=()=>save('confirmed');$('later').onclick=()=>save('later')
  $('export').onclick=()=>location.href='/orientations.toml'
  $('close').onclick=()=>$('detail').close();$('back').onclick=()=>$('finish').close()
  $('blink').onpointerdown=e=>{e.target.setPointerCapture(e.pointerId);compare(true)}
  $('blink').onlostpointercapture=()=>compare(false)
  window.onblur=()=>compare(false)
  window.onkeydown=e=>{
    if(e.altKey||e.metaKey||e.ctrlKey||e.target.matches('input,textarea,select')||document.querySelector('dialog[open]'))return
    const action={ArrowLeft:()=>advance(-1),ArrowRight:()=>advance(1),Enter:()=>$('confirm').click(),s:()=>$('later').click(),' ':()=>compare(true)}[e.key]
    if(action){e.preventDefault();if(!e.repeat)action()}
  }
  window.onkeyup=e=>{if(e.key===' '&&blink)compare(false)}
  window.onbeforeunload=e=>{if(dirty||busy){e.preventDefault();e.returnValue=true}}
  navigate(assets.find(a=>state(a)==='todo')||assets.find(a=>state(a)==='later')||assets[0])
}
start().catch(fail)
