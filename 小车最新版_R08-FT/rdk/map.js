'use strict'
const $=id=>document.getElementById(id)
const put=(id,t)=>{$(id).textContent=t}
const get=async path=>{
  const r=await fetch(path,{cache:'no-store',signal:AbortSignal.timeout(4500)})
  if(!r.ok) throw Error(r.status)
  return r.json()
}
const paint=(id,values)=>{
  $(id).replaceChildren(...Object.entries(values).map(([label,val])=>{
    const row=document.createElement('div'),k=document.createElement('small'),b=document.createElement('b')
    k.textContent=label;b.textContent=val??'—';row.append(k,b);return row
  }))
}
const legend={
  base:['原始图案','#647772'],line:['标准赛道','#142e32'],raw:['纯编码器','#be7c30'],
  fused:['融合位置 · 虚线为推算','#146fd2'],seen:['相机观测','#08a57b'],memory:['短时记忆','#9656cf'],
  obstacles:['障碍 · 橙色为估计','#d3453e'],target:['回线参考','#e6af08'],scan:['定向转角 / 历史扫描','#1aaebf'],
  candidates:['正反向候选','#865adc'],uncertainty:['估计范围','#87acd2']
}
let course, local=false, current, replay=false, rows=[], playing=false, paused=false, clear=0, generation=0
const colors=key=>legend[key][1]
const visible=key=>$('show-'+key).checked
for(const [id,[name,color]] of Object.entries(legend)){
  const l=document.createElement('label'),c=document.createElement('input')
  c.type='checkbox';c.id='show-'+id;c.style.accentColor=color;c.checked=id!=='candidates';c.onchange=()=>{draw();updateSides(current)}
  l.append(c,name);$('layers').append(l)
}
const bg=new Image()
bg.onload=draw
bg.src='/course.png'
get('/course.json').then(x=>{course=x;draw()}).catch(()=>put('stage','地图读取失败'))
const canvas=$('map'),cx=canvas.getContext('2d')
function located(n){
  return !!(n.anchored&&n.pose&&n.localized!==false&&n.error<=155&&
    n.pose[0]>=0&&n.pose[0]<=6200&&n.pose[1]>=0&&n.pose[1]<=2000&&(n.online||n.ended))
}
function estimated(n){
  return !!(n.anchored&&n.pose&&n.estimate!==false&&n.pose[0]>=0&&n.pose[0]<=6200&&n.pose[1]>=0&&n.pose[1]<=2000)
}
function outOfBounds(n){
  return !!(n.anchored&&n.pose&&n.estimate!==false&&(n.pose[0]<0||n.pose[0]>6200||n.pose[1]<0||n.pose[1]>2000))
}
const sideLabel=o=>({L:'左',R:'右'})[o.side]||'?'
function updateSides(n){
  const pins=n?.rage_pins||[], measured=(n?.obstacles||[]).filter(o=>o.track)
  const lines=[]
  if(pins.length)lines.push((n.disabled?.includes('map')?'标定只读 · 地图已禁用':'紫色菱形 · 标定预案')+'　'+pins.map(p=>
    p.number+' 号'+(p.side==='R'?'左绕':'右绕')+(p.number===n.rage_pin?'（建议中）':'')).join('　·　'))
  if(measured.length)lines.push('实测障碍　'+measured.map((o,i)=>(i+1)+' 号 '+(o.side==='?'?'待判侧':sideLabel(o)+'侧')).join('　·　'))
  $('sideList').hidden=!lines.length||!visible('obstacles')
  put('sideList',lines.join('　｜　'))
}
function draw(){
  if(!course||!canvas.clientWidth)return
  const n=current||{}, pose=n.pose, fixed=estimated(n)
  const dpr=Math.min(2,window.devicePixelRatio||1),w=canvas.clientWidth,h=canvas.clientHeight
  const cw=Math.round(w*dpr),ch=Math.round(h*dpr)
  if(canvas.width!==cw||canvas.height!==ch){canvas.width=cw;canvas.height=ch}
  cx.setTransform(dpr,0,0,dpr,0,0);cx.clearRect(0,0,w,h)
  const z=local&&fixed?Math.min(w/1350,h/1100):Math.min((w-16)/6200,(h-12)/2000)
  cx.translate(w/2,h/2);cx.scale(z,z)
  if(local&&fixed){cx.rotate(-Math.PI/2-pose[2]*Math.PI/180);cx.translate(-pose[0],-pose[1])}
  else cx.translate(-3100,-1000)
  const path=(arr,color,width=2,dash=[])=>{
    if(!arr||!arr.length)return
    cx.beginPath();cx.strokeStyle=color;cx.lineJoin='round';cx.lineCap='round'
    cx.lineWidth=width/z;cx.setLineDash(dash.map(x=>x/z))
    for(const [x,y] of arr)cx.lineTo(x,y)
    cx.stroke();cx.setLineDash([])
  }
  const dot=(p,r,color)=>{cx.fillStyle=color;cx.beginPath();cx.arc(p[0],p[1],r,0,2*Math.PI);cx.fill()}
  cx.fillStyle='#fff';cx.fillRect(0,0,6200,2000)
  if(visible('base')&&bg.naturalWidth){
    cx.globalAlpha=.44;cx.drawImage(bg,...course.crop,0,0,6200,2000);cx.globalAlpha=1
  }
  if(visible('line')){
    for(const p of [course.line,...course.bars])path(p,colors('line'),Math.max(2,20*z))
    for(const i of [0,...course.gates,course.line.length-1])dot(course.line[i],4/z,'#166661')
  }
  function drawObstacles(){
    if(!visible('obstacles'))return
    for(const p of n.rage_pins||[]){
      const active=n.rage_pin===p.number, ink='#663b97'
      cx.save();cx.translate(p.x,p.y)
      if(local&&fixed)cx.rotate(Math.PI/2+pose[2]*Math.PI/180)
      cx.scale(1/z,1/z)
      cx.beginPath();cx.moveTo(0,-13);cx.lineTo(13,0);cx.lineTo(0,13);cx.lineTo(-13,0);cx.closePath()
      cx.fillStyle=active?ink:'white';cx.fill()
      cx.strokeStyle=ink;cx.lineWidth=2;cx.stroke()
      cx.fillStyle=active?'white':ink;cx.font='bold 12px sans-serif'
      cx.textAlign='center';cx.textBaseline='middle';cx.fillText(p.number,0,0);cx.restore()
    }
    for(const o of n.obstacles||[]){
      const pt=[o.x,o.y],r=Math.max(9/z,40)
      if(o.track && course.line[o.station])path([course.line[o.station],pt],'#a56b30',1.6)
      dot(pt,r+1.5/z,'white');dot(pt,r,o.confirmed?colors('obstacles'):'#ffbf64')
      cx.save();cx.translate(...pt)
      if(local&&fixed)cx.rotate(Math.PI/2+pose[2]*Math.PI/180)
      cx.fillStyle=o.confirmed?'white':'#573206';cx.font='bold '+(12/z)+'px sans-serif'
      cx.textAlign='center';cx.textBaseline='middle'
      cx.fillText(o.track?sideLabel(o):o.confirmed?o.section:'?',0,0);cx.restore()
    }
  }
  // Render history even if the current packet has no usable pose. Break
  // segments at a missing interval or a relock instead of drawing a jump.
  for(const layer of ['raw','fused']){
    if(!visible(layer))continue
    let segment=[], dashed=false
    const flush=()=>path(segment.map(a=>layer==='raw'?a.slice(3,5):a.slice(1,3)),
      layer==='fused'&&dashed?'#bb6906':colors(layer),layer==='raw'?2:3,layer==='raw'?[6,4]:dashed?[4,5]:[])
    for(const a of n.trail||[]){
      const b=segment.at(-1), dr=!!a[5]
      if(b&&(a[0]-b[0]>300||(layer==='fused'&&Math.hypot(a[1]-b[1],a[2]-b[2])>180))){
        flush();segment=[]
      }else if(b&&dr!==dashed){flush();segment=[b]}
      dashed=dr;segment.push(a)
    }
    flush()
  }
  if(n.last_fix&&!located(n)){
    dot(n.last_fix,6/z,'#1365b8')
    if(fixed)path([n.last_fix,pose],'#bb6906',1,[3,5])
  }
  if(visible('candidates'))for(const h of n.hypotheses||[]){
    const [x,y,deg]=h.pose,t=deg*Math.PI/180,c=h.sign>0?'#865adc':'#c63e56'
    dot([x,y],4/z,c)
    path([[x,y],[x+160*Math.cos(t),y+160*Math.sin(t)]],c,3)
    cx.fillStyle=c;cx.font='bold '+12/z+'px sans-serif'
    cx.fillText(h.sign>0?'正':'逆',x+6/z,y-6/z)
  }
  if(!fixed){
    drawObstacles()
    if(outOfBounds(n)){
      const clamped=[Math.max(40,Math.min(6160,pose[0])),Math.max(40,Math.min(1960,pose[1]))]
      if(n.last_fix)path([n.last_fix,clamped],'#d3453e',1.5,[3,5])
      cx.save();cx.translate(...clamped);cx.rotate(pose[2]*Math.PI/180);cx.scale(1/z,1/z)
      cx.beginPath();cx.moveTo(15,0);cx.lineTo(-10,-9);cx.lineTo(-6,0);cx.lineTo(-10,9);cx.closePath()
      cx.lineWidth=2;cx.strokeStyle='white';cx.stroke();cx.fillStyle='#d3453e';cx.fill();cx.restore()
      cx.save();cx.translate(...clamped);cx.scale(1/z,1/z)
      cx.fillStyle='#d3453e';cx.font='bold 11px sans-serif';cx.textAlign='center'
      cx.fillText('越界',0,-16);cx.restore()
    }
    return
  }
  const p=pose.slice(0,2)
  if(visible('uncertainty'))dot(p,n.error,'#1682ff30')
  if(visible('scan'))for(const [deg,,x=p[0],y=p[1]] of n.scan||[]){
    const t=deg*Math.PI/180
    path([[x,y],[x+310*Math.cos(t),y+310*Math.sin(t)]],'#1aaebf4d',2)
  }
  if((n.projected||n.calibrated)&&visible('seen'))path(n.seen,colors('seen'),4)
  if((n.projected||n.calibrated)&&visible('memory'))for(const a of n.memory||[])dot(a,3/z,colors('memory'))
  if(visible('target')&&n.target){path(n.plan?.length?n.plan:[p,n.target],colors('target'),3,[5,4]);dot(n.target,4/z,colors('target'))}
  drawObstacles()
  cx.translate(...p);cx.rotate(pose[2]*Math.PI/180);cx.scale(1/z,1/z)
  cx.beginPath();cx.moveTo(15,0);cx.lineTo(-10,-9);cx.lineTo(-6,0);cx.lineTo(-10,9);cx.closePath()
  cx.lineWidth=2;cx.strokeStyle='white';cx.stroke();cx.fillStyle=!n.online?'#647772':located(n)?'#146fd2':'#bb6906';cx.fill()
}
const control={LOCAL:'底层控制',LIVE:'实时视觉',MEM:'记忆引导',MAP:'地图引导',SWEEP:'局部搜索',SPIN:'整周搜索',STOP:'已停车',WAIT:'等待',HOLD:'等待引导'}
const codes={NO_TARGET:'附近没有可达的回线点',RECHECK:'超声复核后按视觉判侧',SIDE:'视觉判侧',MAP_TURN:'地图定向转向',RETRY:'验线未通过，重新规划',SETTLE:'刹停复核',VISION:'视觉判侧直转',SONAR:'超声直转',SCAN:'超声扫描后转出',ENCODER:'轮差异常',ACTIVE_WAIT:'等待',CONFLICT:'观测冲突',NO_CAMERA:'无相机',NO_NAV:'无新遥测',DISCONNECTED:'本次救援已禁用',UNCALIBRATED:'未标定',AMBIG:'图案或遮挡',NO_LINE:'未见主线',TIME:'救援超时',DISTANCE:'里程到限',VERIFY:'救援后验线失败',HANDOFF:'引导后交接',ACTIVE:'救援中',LOCAL:'灰度恢复',SPLIT:'分离黑段',OFFSET:'横向偏移',OK:'通过',LIMIT:'纠偏到限',LOST:'纠偏时丢线',INVALID:'无有效线',STALE:'帧过期',SCAN_LIMIT:'累计转角到限',LINK:'引导中断',CLEARANCE:'净空不足',LINE_LOST:'丢线超时'}
const states={WAIT:'待发车',DRIVING:'行驶中',TRACK:'灰度循迹',PROBE:'探线',WAIT_LINE:'等待回线',TURN_LEFT:'左转',TURN_RIGHT:'右转',VISION_GUIDE:'视觉引导',VISION_HOLD:'等待视觉',VISION_RESCUE:'视觉救援',
  'STOP FINISH':'终点停车','STOP ESTOP':'网页急停','STOP LIFTED':'悬空保护停车','STOP LINE_LOST':'丢线停车','STOP LINE_AMBIGUOUS':'线形不明确停车','STOP MOTOR_INIT':'电机初始化失败','STOP ENCODER_RATE':'编码器速率异常','STOP CONTROL_TIMEOUT':'控制超时','STOP CORNER_TIMEOUT':'转弯超时','STOP AVOIDANCE':'避障失败停车','STOP AVOIDANCE_STALL':'避障停滞','STOP MOTOR_CONFIG':'电机配置异常','STOP SYSTICK':'系统时钟异常','STOP SONAR_INIT':'超声初始化失败'}
const phases={WAIT:'待发车',FOLLOW:'循迹',CHECK:'复核障碍',SCAN:'扫描障碍',TURN_OUT:'向外绕行',SHIFT_OUT:'向外移位',ALIGN:'对正黑线',PASS:'通过障碍',TURN_IN:'转回赛道',REJOIN:'搜索回线',STOPPED:'已停止',VERIFY:'回线验线',RESCUE:'丢线救援'}
const reasons={WAIT:'制动复测',LEFT:'左侧净空不足',RIGHT:'右侧净空不足',FRONT:'前方净空不足',SETTLE:'分段刹停复测',IDLE:'空闲',STALE:'视觉帧过期',INVALID:'无有效引导',CONFIRM:'等待连续帧确认',DRIVING:'正在引导',GRAY:'灰度检出黑线',BLOCKED:'引导受阻',LOCKED:'已锁定'}
Object.assign(codes,{
  CROSS_ALIGN:'救援全黑 · 沿地图方向对正',CROSS_DONE:'转向完成，等待灰度接管',FINISH_GUARD:'终点区域禁止转向',
  REALIGN:'逆行纠向',REALIGN_LIMIT:'纠向超出预算',ALIGN_WAIT:'等待灰度验线',
  SWEEP_BLOCKED:'旋转范围有障碍',REAR:'近期车尾通路不足',BORDER:'接近场地边界',SCAN_CONFIRM:'本次扫描复核',
  HIGH:'高',MEDIUM:'中',LOW:'低',IDLE:'未求援',PREPARE:'只预规划，未授权',REPLAN:'重选目标',TURN:'定向转向',DRIVE:'差速前进',
  TURN_R:'原地右转',TURN_L:'原地左转',BRAKE:'制动',GRAY:'灰度接管',FRONT:'前方受阻，等候复测',RANGE_WAIT:'距离不足，制动复测',
  S_SEARCH:'地图辅助 S 形找线',SEARCH:'小角度恢复定位',PROBE_LIMIT:'试探额度已用完',ADJUST:'调整朝向后重算',PRESET:'赛场固定标定点',CURRENT_PIN:'本次地图共识',LOCAL_LINE:'当前赛道线',
  ECHO_MISMATCH:'回波距离不符',VOTE_CONFLICT:'观测不足或冲突',
  '-':'无故障',SONAR:'超声异常',NO_SPACE:'绕行空间不足',MANEUVER_TIMEOUT:'绕行动作超时',LINE_TIMEOUT:'找线超时',
  APPROACH:'接近障碍',BLOCK_F:'前方受阻',BLOCK_L:'左侧受阻',BLOCK_R:'右侧受阻',NEAR_F:'前方过近',NEAR_L:'左侧过近',NEAR_R:'右侧过近',
  POST_F:'回线后前方有障碍',POST_NEW:'回线后另一侧触发',POST_OLD:'回线后原侧触发',
  COVER:'黑线覆盖不足',EDGE:'边缘触线不稳',GAP:'空白段过长',INTERRUPT:'验线中断',INTERRUPTED:'救援中断',JUMP:'线位突变',MASK:'灰度分布异常',RANGE:'障碍距离不足',STEP:'轮位移异常',WHEEL:'车轮行程不足',STOP:'停车',TIMEOUT:'超时',RESET:'已重置',
  MATCH:'与底图吻合',UNMATCHED:'未匹配',NONE:'无',memory:'短时记忆',map:'地图引导',sweep:'局部搜索',spin:'整周搜索',
  CONFIRM:'等两帧确认',DELAY:'未到时机',EXPIRED:'记忆过期',GRAY_OK:'灰度验线成功',
  UNLOCALIZED:'定位不足',OBSTACLE:'正前方障碍',SCANNING:'扫线进行中',OBSERVE:'观察模式',STOP:'已停车'
})
const rageSources={...codes,PRESET:'按标定点直接绕行',SONAR:'超声直转',VISION:'按 RDK 建议直转',RECHECK:'超声复核后按 RDK 建议'}
const stratState={ACTIVE:'已给出建议',READY:'可用',DISABLED:'已禁用',BLOCKED:'拦截'}
function strategyText(strat){
  if(!strat)return '—'
  const names=[['live','实时'],['mem','记忆'],['map','地图'],['sweep','扫线'],['spin','360°']]
  return names.filter(([k])=>strat[k]).map(([k,label])=>{
    const item=strat[k]
    if(!item)return label+':—'
    const s=stratState[item.state]||item.state
    const r=item.reason&&item.reason!=='OK'?'('+(codes[item.reason]||item.reason)+')':''
    return label+':'+s+r
  }).join(' · ')
}
const explain=(x,dict=codes)=>dict[x]?dict[x]+' · '+x:x||'—'
const visText=(x,mode)=>!x?'—':(x.startsWith('VIS=OK')?'接收正常':mode==='observe'?'观察模式未发送':'接收超时')+' · '+x
function eventText(line,mode){
  if(!line)return ''
  if(states[line])return explain(line,states)
  if(line.startsWith('VIS='))return visText(line,mode)
  const fields=Object.fromEntries(line.split(' ').map(a=>a.split('=')))
  const name=line.startsWith('WAIT ')?'等待起跑':line.startsWith('STOP GRAY')?'停车灰度':
    fields.AVOID?phases[fields.AVOID]:fields.GUIDE?(control[fields.GUIDE]||codes[fields.GUIDE]):
    fields.CHECK_RAW?codes[fields.WHY]:fields.VERIFY_EXIT?codes[fields.VERIFY_EXIT]:
    fields.RESCUE_EXIT?codes[fields.RESCUE_EXIT]:fields.TURN_RAW?'绕行测距':fields.ALIGN_STAGE?'对正阶段':line==='REJOIN_GRACE'?'回线宽限期':''
  return name?name+' · '+line:line
}
function render(n,v={},s={},logs=[]){
  current=n
  try{draw()}catch(err){
    console.error('地图绘制失败',err)
    put('quality','地图绘制失败')
    return
  }
  const mode={observe:'观察模式',full:'视觉辅助模式',live:'视觉辅助模式',rage:'狂暴模式'}[n.mode]
  const owner=n.ended?'STOP':n.online?n.source:s.stopped?'STOP':s.fresh?s.owner:'WAIT'
  put('mode',mode||'只读');put('authority',explain(owner,control))
  const cities=['西安','敦煌','喀什','巴格达','罗马']
  const fixed=estimated(n), oob=outOfBounds(n)
  put('stage',fixed?'第 '+n.section+' 段 · '+cities[n.section-1]+' → '+cities[n.section]:oob?'里程计越界 · 等待重锁':n.ms?'保留历史 · 等待定位':'等待起点定位')
  put('quality',(({FIX:'融合定位',DR:'里程推算 · 虚线',FROZEN:'位置冻结',UNKNOWN:'未定位'})[n.quality]||'历史记录')+' · '+(n.calibrated?'相机已标定':'相机未核验'))
  put('time',n.ms?'T + '+((n.run_ms??n.ms)/1000).toFixed(2)+' s':n.ended||s.stopped?'已停车':'待发车')
  updateStopwatch(n,s)
  const fix=n.correction
  paint('stats',{
    '行驶方向':({FORWARD:'正向',SUSPECT:'疑似逆行',REVERSE:'逆向',UNKNOWN:'方向待确认'})[n.direction]||'未记录',
    '当前 / 最远进度 · mm':n.peak_mm==null?'—':(10*n.progress)+' / '+n.peak_mm,
    '轮程 · mm':n.path_mm??'—',
    '正反候选 · 分数越低越好':(n.hypotheses||[]).map(h=>(h.sign>0?'正 ':'逆 ')+h.score).join(' / ')||'—',
    '最近定位事件':fix?(fix.reason==='CURVE'?'曲线修正 ':'拒绝跳变 ')+fix.mm+' mm / '+fix.deg+'°':'—',
    '轴心 X / Y · mm':fixed?n.pose.slice(0,2).join(' / '):oob?n.pose.slice(0,2).join(' / ')+' (越界)':'—','航向 · 右为 0°':(fixed||oob)?n.pose[2]+'°':'—','预计误差尺度':(fixed||oob)?n.error+' mm':'—','视觉横向修正':n.delta==null?'—':n.delta+' mm','视觉匹配 / 地标':(n.matches||0)+' / '+(n.landmarks||0),'已确认 / 候选':(n.obstacles||[]).filter(a=>a.confirmed).length+' / '+(n.obstacles||[]).filter(a=>!a.confirmed).length})
  updateSides(n)
  const bits=(n.ended?s.gray:null)||n.mask||s.gray||'--------'
  $('channels').replaceChildren(...[...bits].map((a,i)=>{
    const el=document.createElement('span');el.textContent='C'+(i+1)
    if(a==='1'){el.style.background='#113537';el.style.color='white'}
    return el
  }))
  const valid=v.valid??n.valid
  put('fps',replay?n.size?'已录制':'无摄像头':v.stale?'画面过期':v.camera?(v.healthy===false?'帧异常':Number(v.fps).toFixed(1)+' fps'):'相机离线')
  paint('view',{'图像偏移':valid?(v.off??n.offset):n.ambiguous?'无法判别':'未检出','横线候选':n.finish_hint?'终点附近 · 待灰度确认':(v.fin??n.fin)?'有 · 待灰度确认':'无','前方走势':({left:'左弯',right:'右弯',straight:'直行'})[v.ahead||n.ahead]||'待确认','原检测框 · 画面位置':['未见','左','右','中'][v.obs??n.obs],'发送帧':n.mode==='observe'||!(n.tx??v.tx)?'未发送':'#'+(n.seq??v.seq??'—')})
  const used=n.used??s.used
  const ranges=(n.ranges||[]).map(a=>a===65535?'远':a||'未知').join(' / ')
  const proposal=n.proposal==='SIDE'&&n.rage_pin?'标定点 '+n.rage_pin+' 判侧':explain(n.proposal,control[n.proposal]?control:codes)
  const state=s.state||n.state||(n.event?.startsWith('STOP ')?n.event:n.online?'DRIVING':n.ended?'STOP':'WAIT')
  const sonar=s.sonar?.replace(/NO_ECHO|STALE|CLEAR|WAIT/g,k=>({NO_ECHO:'无回波',STALE:'已过期',CLEAR:'畅通',WAIT:'等待'})[k])
  paint('metrics',{'车辆状态':explain(state,states),'避障阶段':explain(n.online?n.phase:s.avoid||n.avoid||n.phase,phases),
    '避障故障':explain(s.fault||n.fault),'灰度 · 左至右':bits,
    '左右轮 PWM 指令':n.ended||(!n.online&&s.stopped)?'已停车':n.online?n.pwm.map(a=>a/10+'%').join(' / '):s.fresh?s.pwm:'无新指令',
    '超声 L / F / R · mm':ranges||sonar,'授权 / 建议 / 实际控制':(n.allowed?'已授权':'未授权')+' · 建议 '+proposal+' · 实际 '+explain(owner,control),
    '救援阶段 / 定位可信度':explain(n.stage,{...codes,WAIT:'制动等待',VERIFY:'灰度验线'})+' · '+explain(n.confidence,{...codes,LOST:'失效'}),
    '规划依据':n.recovery===4?'全黑触线 · 赛道前进方向':n.recovery===3?'已授权纠向 · 仅旋转':n.proposal==='REALIGN'?'连续逆向匹配 · 等待核心板授权':n.target?'赛道目标点与超声净空':'—',
    '规划可行方向':Object.entries(n.permissions||{}).map(([k,v])=>({forward:'直行',left:'左弧',right:'右弧',turn_l:'左旋',turn_r:'右旋'})[k]+(v?' ✓':' ×')).join('  ')||'—',
    '目标 X / Y · mm':n.target?.join(' / ')||'—',
    '预计转角':n.plan_angle==null?'—':(n.plan_angle<0?'左 ':'右 ')+Math.abs(n.plan_angle)+'°',
    '核心板执行 / 反馈':explain(n.actual,{...codes,LOCAL:'底层控制'})+' · '+explain(n.why||s.why,reasons),
    '动作尝试 / 验线重试':(n.budget?.attempts??'—')+' / '+(n.retries??0),
    '最近预算结余 · 时间 / 里程 / 转角':n.budget?.ms!=null?(n.budget.ms/1000).toFixed(1)+' s · '+n.budget.mm+' mm · '+n.budget.deg+'°':'—',
    '原地转向限制':explain(n.pivot_denial,codes),
    '最近 MAP 执行 · 左右 PWM':n.last_action? n.last_action.pwm.map(a=>a/10+'%').join(' / ')+' · '+n.last_action.ms+' ms':'—',
    '最近一次拒绝':explain(n.last_denial,reasons),
    '判侧依据':explain(n.side_basis,codes),
    '救援策略':strategyText(n.strategy),
    '判侧建议 · 障碍物':({1:'左侧',2:'右侧'})[n.side_hint]||'暂无可靠判侧',
    '实际选边依据':explain(n.side_source,n.mode==='rage'?rageSources:codes),'实际绕行':({'-1':'左绕','1':'右绕'})[n.bypass]||'—',
    '遥测坏帧':n.bad_nav??'—',
    '主要拦截原因':explain(n.block_reason,codes),
    '本趟执行过的引导':Object.entries(control).filter(([k])=>used&({LIVE:1,MEM:2,MAP:4,SWEEP:8,SPIN:16}[k]||0)).map(a=>explain(a[0],control)).join(' / ')||'无',
    '交还循迹 / 窗口累计转角':(n.hands??s.handoffs??0)+' 次 · '+(n.angle||0)+'°',
    '避障触发':explain(s.trigger||n.trigger),'验线结果':explain(s.verify||n.verify),'引导状态':explain(s.why||n.why,reasons),'救援结果':explain(n.result||s.result,{...codes,...states}),
    '重新定位':n.relocks==null?'—':n.relocks+' 次',
    '前方线点 · 右 / 前':(v.ground||n.ground)?(v.ground||n.ground).join(' / ')+' mm':'—',
    '路线候选':explain(n.candidate),
    '关闭的辅助项':(n.disabled||[]).map(k=>explain(k)).join(' / ')||'无',
    '编码器':n.enc?.length?n.enc.join(' / '):s.enc,'STM32 接收视觉帧':visText(s.vis||n.vis,n.mode),
    '最近引导事件':explain(s.guide||n.guide,{...control,HANDOFF:'交还循迹'})})
  if(!paused){
    const box=$('logs')
    box.textContent=logs.filter(x=>x.ts>=clear).map(x=>'['+x.t+'] '+eventText(x.line,n.mode)).join('\n')||(clear?'已清屏':eventText(n.event,n.mode)||'等待 STM32')
    box.scrollTop=box.scrollHeight
  }
}
let timer, serial=0, shown=0, preload
const film=$('film'), brush=film.getContext('2d')
function requestFrame(i){
  const img=new Image()
  img.src='/runs/'+$('runs').value+'/'+i
  return {i,img,ready:img.decode().then(()=>true,()=>false)}
}
function drawFrame(img,n){
  film.width=img.naturalWidth;film.height=img.naturalHeight
  brush.drawImage(img,0,0)
  if(!$('marks').checked||!n.raw_frame)return
  brush.scale(film.width/320,film.height/240)
  brush.lineWidth=1.8
  function stroke(pts,color){
    brush.strokeStyle=color;brush.beginPath()
    for(const [x,y] of pts)brush.lineTo(x,y)
    brush.stroke()
  }
  if(n.ribbon?.length>1)stroke(n.ribbon,n.valid?'#14fa95':'#fd9231')
  if(n.bar)stroke([n.bar.slice(0,2),n.bar.slice(2)],'#fe5353')
  if(n.box){brush.strokeStyle='#ffa90a';brush.strokeRect(...n.box)}
}
async function show(i){
  if(!rows.length)return false
  i=Math.max(0,Math.min(rows.length-1,i))
  const id=++serial,n=rows[i]
  const item=n.size?(preload?.i===i?preload:requestFrame(i)):null
  const decoded=item&&await item.ready
  if(id!==serial||!replay)return false
  shown=i
  $('seek').value=i
  const prefix=rows.slice(0,i+1)
  const trail=prefix.filter(x=>x.anchored&&x.pose&&x.raw&&(x.online||x.ended)).map(x=>[x.ms,...x.pose.slice(0,2),...x.raw,+!located(x)])
  const scan=prefix.filter(x=>estimated(x)&&(['SPIN','SWEEP'].includes(x.source)||(x.source==='MAP'&&x.pwm?.[0]*x.pwm?.[1]<0))).map(x=>[x.pose[2],x.source,...x.pose.slice(0,2)])
  render({...n,trail,scan},{},{},prefix.slice(-100).filter((x,i,a)=>x.event&&(!i||x.event!==a[i-1].event)).map(x=>({ts:Infinity,t:(x.t/1000).toFixed(1),line:x.event})))
  film.hidden=!decoded
  $('empty').hidden=!!decoded
  $('marks').disabled=!n.raw_frame
  if(decoded)drawFrame(item.img,n)
  else put('empty',n.size?'画面读取失败':'本帧无相机画面')
  put('elapsed','#'+i+' · '+(n.t/1000).toFixed(2)+' s')
  put('fps',!n.size?'无摄像头':!n.raw_frame?'旧录像 · 标注已嵌入':
      n.age_ms==null?'无行车采样':'遥测早于取帧 '+n.age_ms+' ms')
  preload=rows[i+1]?.size?requestFrame(i+1):null
  return true
}
function halt(){clearTimeout(timer);playing=false;put('play','播放')}
function play(){
  if(!playing)return
  const i=shown
  if(i>=rows.length-1){halt();return}
  timer=setTimeout(async()=>{if(await show(i+1))play()},(rows[i+1].t-rows[i].t)/Number($('speed').value))
}
$('play').onclick=async()=>{
  if(playing)return halt()
  if(!rows.length)return
  if(shown>=rows.length-1&&!await show(0))return
  playing=true;put('play','暂停');play()
}
$('prev').onclick=()=>{halt();show(shown-1)}
$('next').onclick=()=>{halt();show(shown+1)}
$('marks').onchange=()=>{halt();show(shown)}
$('seek').oninput=()=>{halt();show(+$('seek').value)}
$('events').onchange=()=>{halt();show(+$('events').value)}
async function load(){
  halt();rows=[];preload=null;shown=0;serial++;film.hidden=true
  $('empty').hidden=false;put('empty','读取中');render({})
  const token=++generation
  try{
    const data=await get('/runs/'+$('runs').value)
    if(token!==generation)return
    if(!data.length)throw Error()
    rows=data;$('seek').max=rows.length-1
    const end=rows[rows.length-1]
    const lapMs=end.run_ms!=null?end.run_ms:Math.max(0,(end.ms||0)-(rows[0]?.ms||0))
    put('summary',eventText(end.event,end.mode)+'　·　用时 '+formatClock(lapMs)+'　·　避障检查 '+end.encounter+' 次　·　引导交接 '+end.hands+' 次　·　持续循迹 0.8 s '+end.stable+' 次　·　'+rows.filter(x=>x.size).length+' 帧')
    $('events').replaceChildren(new Option('整趟',0))
    let encounter=0,step=0
    rows.forEach((x,i)=>{
      if(x.encounter>encounter||x.allowed&&!rows[i-1]?.allowed){
        const label=x.encounter>encounter?'避障 '+x.encounter:'救援 '+(++step)
        $('events').add(new Option(label+' · '+(x.t/1000).toFixed(1)+'s',rows.findIndex(q=>q.t>=x.t-5000)))
        encounter=x.encounter
      }
    })
    show(0)
  }catch{put('summary','无法读取此趟记录')}
}
$('runs').onchange=load
function mode(isReplay){
  serial++;preload=null;film.hidden=true;$('cam').hidden=isReplay;put('empty','等待画面')
  replay=isReplay;generation++;halt();paused=false;clear=0;trailSeq=null;savedTrail=[];put('pause','暂停滚动')
  $('live').classList.toggle('selected',!replay);$('history').classList.toggle('selected',replay)
  $('playback').hidden=!replay
  $('modePanel').hidden=replay
  $('speedPanel').hidden=replay||!speedSaved
  stopClockTick()
  updateSwitch(null)
  updateEstop(null)
}
$('history').onclick=async()=>{
  mode(true);rows=[];put('link','历史回放');put('rec','只读回放')
  $('cam').removeAttribute('src');$('empty').hidden=false;render({})
  try{
    const keys=await get('/runs');if(!replay)return
    $('runs').replaceChildren(...keys.map(k=>new Option(k.slice(4,12)+' · '+k.slice(13,19),k)))
    if(keys.length)await load();else put('summary','暂无已结束的行车记录')
  }catch{put('summary','无法读取回放列表')}
}
function live(){
  mode(false);$('cam').src='/stream.mjpg';$('empty').hidden=true
}
$('live').onclick=live
$('pause').onclick=()=>{paused=!paused;put('pause',paused?'恢复滚动':'暂停滚动')}
$('clean').onclick=()=>{clear=replay?Infinity:Date.now()/1000;put('logs','')}
$('zoom').onclick=()=>{local=!local;put('zoom',local?'全场总览':'局部 · 车头向上');draw()}
$('collapse').onclick=()=>{const p=$('plot');p.hidden=!p.hidden;put('collapse',p.hidden?'展开':'收起');draw()}
window.addEventListener('resize',draw)
function formatClock(ms){
  const total=Math.max(0,Math.round(Number(ms)||0))
  const m=Math.floor(total/60000),s=Math.floor((total%60000)/1000),cs=Math.floor((total%1000)/10)
  return String(m).padStart(2,'0')+':'+String(s).padStart(2,'0')+'.'+String(cs).padStart(2,'0')
}
let clockState={state:'idle',runMs:0,at:0,timer:0}
function stopClockTick(){if(clockState.timer){clearInterval(clockState.timer);clockState.timer=0}}
function tickStopwatch(){
  if(replay||clockState.state!=='running'){stopClockTick();return}
  const elapsed=clockState.runMs+Math.min(350,Math.max(0,performance.now()-clockState.at))
  put('timerClock',formatClock(elapsed))
}
function updateStopwatch(n,s){
  const ev=n.event||s.state||n.state||''
  let st=(n.timer_state||'').toLowerCase()
  if(!st){
    if(n.ended||s.stopped)st=ev==='STOP FINISH'?'finished':'stopped'
    else if(n.ms)st='running'
    else st='idle'
  }
  const rawMs=n.run_ms!=null?n.run_ms:(n.ms?(replay&&rows.length?Math.max(0,n.ms-(rows[0].ms||0)):n.ms):0)
  const label=st==='finished'?'完赛':st==='running'?'计时中':st==='stopped'?(ev==='STOP ESTOP'?'已急停':ev==='STOP LIFTED'?'悬空停车':'异常停车'):'待发车'
  $('stopwatch').dataset.state=st
  put('timerLabel',label)
  if(st==='running'&&!replay&&n.online){
    clockState.state='running';clockState.runMs=rawMs;clockState.at=performance.now()
    put('timerClock',formatClock(rawMs))
    if(!clockState.timer)clockState.timer=setInterval(tickStopwatch,100)
  }else{
    stopClockTick()
    clockState.state=st;clockState.runMs=rawMs
    put('timerClock',formatClock(st==='idle'?0:rawMs))
  }
}
let switchState=null,pending=false,revision=0,logId='',savedLogs=[],trailSeq=null,savedTrail=[],notice='',noticeUntil=0
let estopState=null,estopSending=false,estopRequested=0,estopError=false
const choices={observe:$('observeMode'),live:$('visionMode'),rage:$('rageMode')}
function updateSwitch(state){
  switchState=state
  drawSpeed()
  for(const [key,button] of Object.entries(choices)){
    button.setAttribute('aria-pressed',String(state?.mode===key))
    button.disabled=!!(replay||pending||!state?.token||state.mode===key)
  }
  const warning=Date.now()<noticeUntil
  $('modeHint').classList.toggle('warn',warning||!!state?.reason?.includes('异常'))
  put('modeHint',pending?'正在切换…':warning?notice:!state?'等待实时状态':state.reason||'可切换 · 服务重启后恢复启动设置')
}
function updateEstop(state){
  estopState=state
  const btn=$('estop')
  btn.hidden=replay
  // A rendering error or missing telemetry must never prevent a live POST.
  const confirmed=!!state?.confirmed
  if(confirmed){estopRequested=0;estopError=false}
  const waiting=!!estopRequested && !confirmed
  btn.classList.toggle('active',!!(estopSending||waiting||confirmed||state?.active))
  btn.disabled=replay||estopSending
  btn.textContent=estopSending?'发送中…':'急停'
  put('estopStatus',replay?'':confirmed?'STM32 已确认急停':
    estopSending?'正在请求急停':estopError?'发送异常，未确认停车，请切断动力':
    waiting&&Date.now()-estopRequested>=1500?'未确认停车，请切断动力':
    waiting||state?.active?'已请求，等待 STM32 确认':
    state?.available===false?'串口不可用':'')
}
$('estop').onclick=async()=>{
  if(replay||estopSending)return
  estopSending=true;estopError=false;estopRequested=Date.now()
  updateEstop(null)
  setTimeout(()=>updateEstop(estopState),1550)
  try{
    const r=await fetch('/estop',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}',signal:AbortSignal.timeout(1200)})
    const result=await r.json()
    if(!r.ok||!result.ok||!result.serial)throw Error('serial')
  }catch{
    estopError=true
  }finally{
    estopSending=false;updateEstop(estopState)
  }
}
for(const [key,button] of Object.entries(choices))button.onclick=async()=>{
  if(replay||pending||button.disabled||!switchState?.token)return
  const token=switchState.token
  pending=true;revision++;noticeUntil=0;updateSwitch(switchState)
  try{
    const response=await fetch('/mode',{method:'POST',headers:{'Content-Type':'application/json','X-Mode-Token':token},
      body:JSON.stringify({mode:key}),signal:AbortSignal.timeout(3000)})
    if(!response.ok)throw Error(response.status)
  }catch(e){
    notice=e.message==='409'?'车辆状态已变化，请重新确认':'无法确认切换结果，请检查连接'
    noticeUntil=Date.now()+3500
  }finally{
    pending=false;revision++;updateSwitch(null)
  }
}
// Speed selection and operating mode are independent. Never overwrite unsaved edits on a poll.
let speedSchema=null, speedSaved=null, speedDraft=[], speedBusy=false, speedMessage=''
const sameSpeed=(a,b)=>!!a&&!!b&&a.length===b.length&&a.every((v,i)=>v===b[i])
function speedName(values){
  return Object.keys(speedSchema.presets).find(k=>sameSpeed(values,speedSchema.presets[k]))||'自定义'
}
function drawSpeed(){
  if(!speedSchema||!speedSaved)return
  const saved=speedSaved, dirty=!sameSpeed(speedDraft,saved.values)
  const locked=speedBusy||replay||!saved.writable||!switchState?.token||pending
  const summary=(!switchState?'等待连接 · ':'')+speedName(saved.values)+' · '+(!switchState?'状态待核对':saved.confirmed?'STM32 已确认':'已保存，待主控确认')
  put('speedSummary',summary)
  $('speedSummary').classList.toggle('warn',!saved.confirmed)
  $('speedSave').disabled=locked||!dirty
  $('speedUndo').disabled=!dirty||speedBusy
  const issue=speedMessage||saved.error
  put('speedHint',issue||(locked?(switchState?.reason||'等待可写状态'):
    dirty?'有未保存修改':saved.confirmed?'参数已生效':'请在非全黑待机状态等待主控回执'))
  $('speedHint').classList.toggle('warn',!!issue)
  for(const b of $('speedChoices').children){
    b.hidden=b.textContent==='自定义'&&!saved.custom
    b.disabled=locked
    b.classList.toggle('selected',b.textContent===speedName(speedDraft))
  }
  Array.from($('speedFields').children).forEach((row,i)=>{
    const input=row.querySelector('input')
    input.disabled=locked
    if(+input.value!==speedDraft[i])input.value=speedDraft[i]
    row.querySelector('output').textContent=speedDraft[i]/10+'%'
  })
}
function chooseSpeed(values){
  speedMessage='';speedDraft=values.slice();drawSpeed()
}
function syncSpeed(state){
  if(!speedSchema||!state)return
  if(!speedSaved||sameSpeed(speedDraft,speedSaved.values))speedDraft=state.values.slice()
  speedSaved=state
  $('speedPanel').hidden=replay
  drawSpeed()
}
async function initSpeed(){
  const schema=await get('/speed')
  if(!Array.isArray(schema.fields))return
  speedSchema=schema
  for(const name of [...Object.keys(schema.presets),'自定义']){
    const b=document.createElement('button')
    b.textContent=name
    b.onclick=()=>chooseSpeed(schema.presets[name]||speedSaved.custom)
    $('speedChoices').append(b)
  }
  schema.fields.forEach(([key,label,min,max],i)=>{
    const row=document.createElement('label'), input=document.createElement('input')
    Object.assign(input,{type:'range',id:'speed-'+key,min,max,step:schema.step||20})
    input.oninput=()=>{speedDraft[i]=+input.value;speedMessage='';drawSpeed()}
    row.append(label,document.createElement('output'),input)
    $('speedFields').append(row)
  })
  syncSpeed(schema)
}
$('speedUndo').onclick=()=>chooseSpeed(speedSaved.values)
$('speedSave').onclick=async()=>{
  if(replay||speedBusy||!switchState?.token)return
  speedBusy=true;speedMessage='';drawSpeed()
  const token=switchState.token
  try{
    const r=await fetch('/speed',{method:'POST',headers:{'Content-Type':'application/json','X-Mode-Token':token},
      body:JSON.stringify({values:speedDraft}),signal:AbortSignal.timeout(3000)})
    if(!r.ok){
      speedMessage=r.status===400?(await r.json()).error:r.status===409?'车辆状态已变化，请停车后重试':'保存失败，请检查板端存储'
      return
    }
    revision++;updateSwitch(null);syncSpeed(await r.json())
  }catch{speedMessage='未收到保存结果，请检查连接'}
  finally{speedBusy=false;drawSpeed()}
}
async function loadSpeed(){
  try{await initSpeed()}
  catch{if(!speedSchema)setTimeout(loadSpeed,4000)}
}
loadSpeed()
async function poll(){
  const version=revision,tab=generation
  if(!replay)try{
    const q=[]
    if(logId)q.push('seen='+logId)
    if(trailSeq!=null)q.push('trail_from='+trailSeq)
    const d=await get('/telemetry'+(q.length?'?'+q.join('&'):''))
    if(!replay&&tab===generation&&version===revision&&!pending){
      updateEstop(d.estop)
      if(d.logs){savedLogs=d.logs;logId=d.log_id||''}
      const nav=d.nav||{}
      if(nav.trail_seq!=null){
        if(nav.trail_reset||trailSeq==null)savedTrail=nav.trail||[]
        else if(nav.trail?.length){
          savedTrail.push(...nav.trail)
          if(savedTrail.length>1600)savedTrail=savedTrail.slice(-1600)
        }
        trailSeq=nav.trail_seq
        nav.trail=savedTrail
      }
      updateSwitch(d.switch)
      syncSpeed(d.speed)
      put('link','● 已连接')
      const r=d.record
      put('rec',!r?'录像关闭':r.error?'写入异常 · '+r.error:(r.key?'● 记录中':'录像就绪')+' · 丢帧 '+r.drops)
      render(nav,d.vision,d.stm32,savedLogs)
    }
  }catch{if(!replay){trailSeq=null;stopClockTick();updateSwitch(null);updateEstop(null);put('link','连接中断');put('authority','数据过期')}}
  setTimeout(poll,200)
}
live();poll()
