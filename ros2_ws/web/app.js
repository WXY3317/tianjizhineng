import * as T from 'three'
import {OrbitControls} from './vendor/examples/jsm/controls/OrbitControls.js'
import {STLLoader} from './vendor/examples/jsm/loaders/STLLoader.js'

const $ = id => document.getElementById(id)
const model = await fetch('/model').then(r=>r.json())
const sides = Object.keys(model.groups)
let group='left', ik=false, state, target=[], bodySnapshot=null, busy=false
const unit=()=>$('unit').value==='deg'?180/Math.PI:1
const number=(n,d=4)=>Number(n.toFixed(d))
const names=()=>model.groups[group]
const arm=()=>group==='left'||group==='right'
const hasIk=()=>arm()||group==='body'
const posOnly=()=>group==='body'&&$('posOnly').checked
function message(text,error=false){
  $('msg').textContent=text
  $('msg').classList.toggle('err',error)
}
const labels=['X','Y','Z','Roll','Pitch','Yaw']
$('pose').innerHTML=labels.map((l,i)=>'<label>'+l+' · '+(i<3?'mm':'°')+'<input type="number" step="any"></label>').join('')
const poseInputs=[...$('pose').querySelectorAll('input')]
const cards=[['left','左臂法兰','#86b5ff'],['right','右臂法兰','#65d8c0'],['body','躯干 BD_J6','#f4b960']]
$('readouts').innerHTML=cards.map(([,label,color])=>'<div class="card"><b><i class="dot" style="background:'+color+'"></i>'+label+'</b><div class="num">'+labels.map(l=>'<span><small>'+l+'</small><span>—</span></span>').join('')+'</div></div>').join('')
function buttons(){
  const locked=busy||!state?.online
  let wristError=false
  const hint=$('wrist')
  hint.textContent=''
  if(arm()&&model.wrist&&Number.isFinite(target[5])){
    const curves=model.wrist[group==='left'?0:1]
    const j6=target[5]*180/Math.PI
    const curve=([a,b,c])=>(a*j6*j6+b*j6+c)*Math.PI/180
    const limits=model.limits[names()[6]]
    const low=Math.max(limits[0],curve(curves[j6>=0?3:2]))
    const high=Math.min(limits[1],curve(curves[j6>=0?0:1]))
    wristError=target[6]<low-1e-6||target[6]>high+1e-6
    hint.textContent='J7 联动范围  '+number(low*unit(),4)+' ~ '+number(high*unit(),4)+
      (unit()===1?' rad':'°')+(wristError?' · 已超限':'')
    hint.style.color=wristError?'#ff9987':''
  }else if(group==='body'&&ik&&model.bodyLimits){
    const [j2Lo,j2Hi]=model.bodyLimits[1]
    hint.textContent='躯干逆解范围 · BD_J6 · J2 限位 '+number(j2Lo*unit(),2)+' ~ '+number(j2Hi*unit(),2)+(unit()===1?' rad':'°')
    hint.style.color=''
  }
  $('send').disabled=locked||wristError||target.length!==names().length||target.some((v,i)=>{
    const [lo,hi]=model.limits[names()[i]]
    return !Number.isFinite(v)||v<lo||v>hi
  })
  $('solve').disabled=locked
  $('posOnly').disabled=locked
  poseInputs.forEach((el,i)=>el.disabled=posOnly()&&i>=3)
  $('grip').disabled=locked||state?.grips[group]==null
  $('sync').disabled=locked
  for(const b of document.querySelectorAll('#groups button,#tabs button,#unit')) b.disabled=busy
}
function rows(){
  $('joints').replaceChildren()
  names().forEach((name,i)=>{
    const row=document.createElement('div')
    row.className='joint'
    row.innerHTML='<b>J'+(i+1)+'</b><output>—</output><input type="range"><input type="number">'
    const [slider,input]=row.querySelectorAll('input')
    const [lo,hi]=model.limits[name].map(v=>v*unit())
    for(const el of [slider,input]){
      el.min=lo;el.max=hi;el.step='any';el.disabled=ik||!state?.online
      el.title='J'+(i+1)+' · '+number(lo)+' ~ '+number(hi)
      el.value=target[i]==null?'':number(target[i]*unit(),6)
      el.oninput=()=>{
        const v=el.valueAsNumber
        target[i]=v/unit()
        if(el===slider)input.value=number(v,6)
        else if(Number.isFinite(v))slider.value=v
        message(!Number.isFinite(v)||v<lo||v>hi?el.title:'目标已编辑，等待发送',!el.validity.valid)
        buttons()
      }
    }
    $('joints').append(row)
  })
  feedback()
}
function sync(){
  target=state?.online&&!ik?names().map(n=>state.q[n]):[]
  bodySnapshot=null
  if(ik&&state?.online&&state.poses[group])poseInputs.forEach((input,i)=>input.value=number(state.poses[group][i],6))
  $('width').value=(state?.grips[group]??0)*1000
  $('width').oninput()
  message(ik?(arm()?'输入第 7 轴法兰目标，计算后确认发送':'输入躯干 BD_J6 目标，计算后确认发送'):'')
  rows()
}
function select(){
  if(!hasIk())ik=false
  Array.from($('groups').children).forEach((el,i)=>el.classList.toggle('active',sides[i]===group))
  $('tabs').hidden=!hasIk()
  Array.from($('tabs').children).forEach((el,i)=>el.classList.toggle('active',i===Number(ik)))
  $('ik').hidden=!ik
  $('posOnlyWrap').hidden=group!=='body'
  $('gripper').hidden=!arm()
  $('title').textContent=ik?(arm()?'法兰目标 · body_base':'躯干 BD_J6 目标 · body_base'):'关节角度'
  $('send').textContent=ik?'发送逆解结果':'发送关节目标'
  $('rangeTitle').textContent=ik?'逆解预览':'调节目标'
  sync()
}
Array.from($('groups').children).forEach((el,i)=>el.onclick=()=>{group=sides[i];select()})
Array.from($('tabs').children).forEach((el,i)=>el.onclick=()=>{ik=!!i;select()})
$('width').oninput=()=>{ $('mm').textContent=$('width').value+'mm' }
$('sync').onclick=sync
$('unit').onchange=rows
$('pose').oninput=()=>{target=[];rows();message('目标已变化，请重新计算')}
$('posOnly').onchange=()=>{target=[];rows();message('求解模式已切换，请重新计算')}
async function command(action,values){
  const onlyPos=action==='ik'&&posOnly()
  const payloadValues=onlyPos?values.slice(0,3):values
  if(!payloadValues.every(Number.isFinite))return message(onlyPos?'请填写完整的 X / Y / Z 数值':'请填写完整的数值',true)
  busy=true;buttons()
  const original=poseInputs.map(el=>el.value)
  const startedGroup=group
  try{
    const response=await fetch('/command',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({action,group,values:payloadValues,body:bodySnapshot,position_only:onlyPos})})
    const result=await response.json()
    if(!response.ok)throw Error(result.error||'请求失败')
    if(action==='ik'){
      const checkCount=onlyPos?3:6
      if(group!==startedGroup||posOnly()!==onlyPos||poseInputs.slice(0,checkCount).some((el,i)=>el.value!==original[i]))return
      target=result.values;bodySnapshot=result.body;rows()
      if(result.position_error_mm!=null){
        const detail=result.orientation_error_deg!=null
          ?'位置误差 '+result.position_error_mm.toFixed(3)+' mm，姿态误差 '+result.orientation_error_deg.toFixed(3)+'°'
          :'仅位置求解，位置误差 '+result.position_error_mm.toFixed(3)+' mm'
        message('逆解成功（'+detail+'），请核对关节目标')
      }else message('逆解成功，请核对关节目标')
    }else message('已向仿真发送'+(action==='move'?'关节目标':'夹爪开度'))
  }catch(e){message(e.message,true)}
  finally{busy=false;buttons()}
}
$('solve').onclick=()=>command('ik',poseInputs.map(el=>el.valueAsNumber))
$('send').onclick=()=>command('move',target)
$('grip').onclick=()=>command('grip',[$('width').valueAsNumber])

let pending=''
$('start').onclick=async()=>{
  pending=state.managed?'stop':'start'
  feedback()
  try{
    const response=await fetch('/command',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({action:pending})})
    const result=await response.json()
    if(!response.ok)throw Error(result.error||'操作失败')
    state=result
    sync()
  }catch(e){message(e.message,true)}
  finally{pending='';feedback()}
}
function feedback(){
  const live=state?.online
  const starting=pending==='start'||state?.starting
  const external=live&&!state?.managed
  $('start').disabled=!state||!!pending||external||busy
  $('start').classList.toggle('stop',!!state?.managed)
  $('start').textContent=pending==='stop'?'正在关闭…':external?'外部仿真运行中':
    state?.managed?'关闭仿真':starting?'正在启动…':'一键启动仿真'
  $('online').textContent=live?'已连接':starting?'等待反馈':'反馈离线'
  if(state?.startError)message(state.startError,true)
  $('online').classList.toggle('ok',!!live)
  const status=state?.status[arm()?'arm':'body']
  $('motion').textContent=live?(status?.error||({moving:'运动中',completed:'已到位',ready:'就绪',fault:'故障'}[status?.state]||'反馈正常')):'等待仿真'
  document.querySelectorAll('#joints output').forEach((el,i)=>el.textContent=live?(state.q[names()[i]]*unit()).toFixed(4):'—')
  document.querySelectorAll('.card').forEach((el,i)=>{
    const pose=state?.poses[cards[i][0]]
    el.querySelectorAll('.num span span').forEach((v,j)=>v.textContent=live&&pose?pose[j].toFixed(1):'—')
  })
  $('gap').textContent=state?.grips[group]!=null?(state.grips[group]*1000).toFixed(1)+' mm':'—'
  buttons()
}
const joints=[]
function update(){
  if(!state?.online)return
  for(const {node,axis,name,linear} of joints){
    const v=linear?(state.grips[name.split('_')[0]]??0)/2:state.q[name]
    if(linear)node.position.copy(axis).multiplyScalar(v)
    else node.quaternion.setFromAxisAngle(axis,v)
  }
}
async function poll(){
  const wasLive=state?.online
  try{
    const next=await fetch('/state',{signal:AbortSignal.timeout(1800)}).then(r=>r.json())
    if(!pending)state=next
  }catch{state=null}
  if(!!wasLive!==!!state?.online)sync()
  feedback();update()
  setTimeout(poll,100)
}
select();poll()

async function viewer(){
  const container=$('view'),renderer=new T.WebGLRenderer({antialias:true,alpha:true})
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.7))
  container.prepend(renderer.domElement)
  const scene=new T.Scene(),camera=new T.PerspectiveCamera(38,1,.02,80)
  camera.up.set(0,0,1)
  const controls=new OrbitControls(camera,renderer.domElement)
  controls.minDistance=.35;controls.maxDistance=10
  const resize=()=>{
    const w=container.clientWidth,h=container.clientHeight
    renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix()
  }
  new ResizeObserver(resize).observe(container);resize()
  function view(angle,elev){
    controls.target.set(0,0,.74)
    const d=Math.max(3.35,2.45/camera.aspect)
    camera.position.set(d*Math.cos(angle),d*Math.sin(angle),.74+elev)
    controls.update()
  }
  $('front').onclick=()=>view(0,0)
  $('side').onclick=()=>view(Math.PI/2,0)
  $('reset').onclick=()=>view(.18,.76)
  $('reset').onclick()
  scene.add(new T.HemisphereLight(0xe0eeff,0x77869c,1.65))
  for(const [x,y,z,power] of [[4,-3,6,2.1],[-2,2,4,2],[2,4,1,.7]]){
    const light=new T.DirectionalLight(0xffffff,power)
    light.position.set(x,y,z);scene.add(light)
  }
  const grid=new T.GridHelper(12,60,0x53667d,0x39465a)
  grid.rotation.x=Math.PI/2;grid.material.transparent=true;grid.material.opacity=.56
  scene.add(grid)
  const xml=new DOMParser().parseFromString(model.xml,'application/xml')
  const links={},loader=new STLLoader(),pending=[]
  const vec=(el,key)=>(el?.getAttribute(key)||'0 0 0').trim().split(/\s+/).map(Number)
  function origin(node,el){
    const o=el.querySelector('origin')
    node.position.fromArray(vec(o,'xyz'));node.rotation.set(...vec(o,'rpy'),'ZYX')
  }
  for(const link of xml.querySelectorAll('robot > link')){
    const name=link.getAttribute('name'),node=links[name]=new T.Group()
    for(const visual of link.querySelectorAll('visual')){
      const mesh=visual.querySelector('mesh'),box=visual.querySelector('box')
      const material=new T.MeshStandardMaterial({color:box?0x29313d:0xa7b4c5,metalness:.19,roughness:.61})
      const add=geometry=>{
        const object=new T.Mesh(geometry,material);origin(object,visual);node.add(object)
      }
      if(mesh)pending.push(loader.loadAsync(mesh.getAttribute('filename').replace('package://marvin_mesh_sim','')).then(add))
      else if(box)add(new T.BoxGeometry(...vec(box,'size')))
    }
  }
  for(const joint of xml.querySelectorAll('robot > joint')){
    const fixed=new T.Group(),node=new T.Group()
    origin(fixed,joint)
    links[joint.querySelector('parent').getAttribute('link')].add(fixed)
    fixed.add(node);node.add(links[joint.querySelector('child').getAttribute('link')])
    if(joint.getAttribute('type')!=='fixed')joints.push({node,name:joint.getAttribute('name'),
      axis:new T.Vector3(...vec(joint.querySelector('axis'),'xyz')).normalize(),linear:joint.getAttribute('type')==='prismatic'})
  }
  scene.add(links.world)
  await Promise.all(pending);update()
  $('loading').hidden=true
  const render=()=>renderer.render(scene,camera)
  controls.addEventListener('change',render)
  new ResizeObserver(render).observe(container)
  setInterval(render,100);render()
}
viewer().catch(e=>{$('loading').textContent='模型加载失败 · '+e.message;console.error(e)})
