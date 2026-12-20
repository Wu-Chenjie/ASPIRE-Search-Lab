import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';

const el=id=>document.getElementById(id);
const stage=el('stage');
const entries=[
  ['载荷支柱与层板',[1,7], '电机对角距 450 mm。前红后白，正 X 指向 D435i。雷达和机载电脑的载荷经四根支柱传到上板。'],
  ['2212 电机与电调',[3,4], '四路电调沿臂固定。图示按 ArduCopter Quad X 编号，俯视右前、左后逆时针，左前、右后顺时针。'],
  ['9450 双叶桨',[5], '240 mm 桨径，127 mm 名义螺距。翼型与扭角为工程近似，禁止按此模型制造飞行桨。'],
  ['弧形桨保',[6], '每个防护弧覆盖 214°，内半径 132 mm。桨尖静态径向余量 12 mm，内侧开口。'],
  ['Livox MID-360',[8], '底面紧贴 3 mm 厚铝板，下方有 4 mm 打印架，四颗 M3×10 法兰螺丝从底部穿入。M12 向后。分线连接稳压 12 V 和 Jetson RJ45。光心在分电板上方约 169 mm。'],
  ['Pixhawk 与接收机',[9,10], '飞控独立减振，箭头朝前。POWER 接电源模块，TELEM2 经 3.3 V 串口适配器到 Jetson，接收机接 RC IN。'],
  ['Jetson Nano B01',[11], '托板缺口朝前，I/O 朝后。按 58 × 86 mm 孔组、四套 M2.5×16 通栓及 5 mm 隔套设计。J48 跳接，J25 接独立 5 V 电源。USB 分别接深度相机和两个串口适配器。'],
  ['RealSense D435i',[12], '前置下俯 15°，后侧 M3 孔距 45 mm。USB 3 数据线固定在计算托板左缘。'],
  ['高脚架',[13], '按实物图的 330 × 265 × 190 mm 外形。顶面由 4 mm 打印托板隔开，泡棉触地面 Z = −194 mm。横梁槽和短管尺寸待量。'],
  ['4S 电池与供电',[14,15], '按 136 × 42 × 29.5 mm 电池占位。电流模块在分电前，机载电脑、雷达及光流分别稳压。'],
  ['线束与适配器',[16], '蓝色网线接 RJ45，黑粗线接 USB 3，紫色下行线接光流 FC，橙色短线连接 ALT 与测距头。'],
  ['下视光流与测距',[17,18,19], '匿名 V4 采用泡棉安装，镜头向下。TFmini-S 独立接 ALT，FC 经电平匹配的串口适配器送 Jetson。'],
  ['上中心板',[20], '106 × 106 mm，中心开孔与四组走线槽。每臂四孔，顶部另加 2 mm 载荷转接板。'],
  ['下分电板',[21], '180 × 118 mm，机臂下侧各两孔。红臂向前。前后长槽供脚架固定，孔槽位置需用实物复核。'],
  ['机臂紧固件',[22], '每臂上方 M2.5×8 四颗穿转接板和上板，下方 M2.5×6 两颗。名义旋入 4 mm，检查嵌件深度。'],
  ['脚架压条与电池托板',[23], '每道弓架配两条带分段凸台的打印上压条和一条下压条。托板前伸兼作相机座，绑带从两条浅槽绕过。'],
  ['脚架紧固件',[24], '四颗 M3×22 自上向下安装。按夹层 17 mm、锁母 4 mm 预留 1 mm 露丝。分解图将下压条与螺母向外移出，实装从弓架侧窗送入。请复核槽是否贯通及夹层实厚。'],
  ['红白机臂',[2], '前红后白，电机对角距 450 mm。根部铜嵌件与双板对齐。']
];
const preset=[
 ['整机',[1.42,.61,.67],[0,.01,0],.82,.56],
 ['俯视',[0,1,.00001],[0,0,0],.68,.68],
 ['机腹',[.37,-1,.32],[0,-.048,0],.31,.25],
 ['接线',[-1,.34,-.45],[-.026,.054,0],.40,.32],
 ['分层',[1.3,.74,.73],[0,.067,0],.81,.83],
 ['双板',[0,1,.000001],[0,0,0],.33,.18],
 ['底面',[0,-1,.000001],[0,0,0],.395,.395],
 ['脚架',[.95,.68,1.35],[0,-.082,0],.47,.37],
 ['螺丝分解',[.73,.46,1.02],[.085,-.021,0],.205,.205],
 ['打印件',[.81,.41,1.2],[0,.053,0],.27,.27]
];
let scene,controls,camera,renderer,groups,mode=0,focus=false;
const home=el('copy').textContent;
const gap=el('gap');
const shift={3:-.027,4:.035,5:.102,6:.002,7:.176,8:.224,9:.012,10:0,11:.095,12:-.024,13:-.13,14:-.091,15:0,17:-.159,18:-.186,19:-.186,23:-.045,24:-.045};
function draw(){renderer.render(scene,camera)}
function resize(){
  const w=stage.clientWidth,h=stage.clientHeight;
  renderer.setSize(w,h);
  const [, , ,minW,minH]=preset[mode];
  const height=Math.max(minH,minW*h/w)*1.13;
  camera.top=height/2;camera.right=height*w/(2*h);
  camera.bottom=-camera.top;camera.left=-camera.right;
  camera.updateProjectionMatrix();draw();
}
function apply(){
  const factor=Number(gap.value)/100;
  el('value').textContent=gap.value+'%';
  for (const g of groups){
    const {id,row}=g.userData;
    g.visible=row.checked && !(id===16 && factor);
    g.position.y=(shift[id]||0)*factor;
    g.position.x=id===12 ? .061*factor : 0;
    if([1,7,23].includes(id)){
      for(const o of g.children)o.visible=mode!==9 || /^(MID_spider|Compute_tray|Lower_bridge|Keyed_strip|Pack_cradle)/.test(o.name);
    }
    if(mode===5){
      g.position.x = id===20 ? -.103 : id===21 ? .053 : 0;
    }
    if(mode===8 && id===13)g.position.y=-.026;
    if(id===23 || id===24){
      for (const o of g.children){
        const y=o.userData.y ??= o.position.y;
        const dz=id===23 ? (o.name.startsWith('Keyed')?.013:o.name.startsWith('Lower')?-.04:-.013)
          : o.name.startsWith('M3x')?.039 : y>0?.025 : o.name.includes('washer')?-.05:-.059;
        const x=o.userData.x ??= o.position.x;
        const outward=o.name.startsWith('Lower') || (id===24 && y<0 && !o.name.startsWith('M3x'));
        o.position.x=x+(mode===8 && outward ? Math.sign(x)*.032 : 0);
        o.position.y=y+(mode===8?dz:0);
      }
    }
    if(id===1){
      const tray=g.children.find(o=>o.name.startsWith('Compute'));
      tray.position.y=.0735+.062*factor;
    }
  }
  draw();
}
function describe(i){
  el('status').textContent=i<0?'01　/　ASSEMBLY':String(i+1).padStart(2,'0')+'　/　COMPONENT';
  el('title').textContent=i<0?'整机布局':entries[i][0];
  el('copy').textContent=i<0?home:entries[i][2];
}
function choose(i){
  mode=i; focus=false;
  document.querySelectorAll('nav button').forEach((b,k)=>b.classList.toggle('on',k===i));
  const visible={5:[20,21],6:[2,3,4,20,21,22],7:[13,21,23,24],8:[13,21,23,24],9:[1,7,23]}[i];
  entries.forEach(e=>e[3].checked=!visible || e[1].some(id=>visible.includes(id)));
  gap.value=i===4?100:0;
  const [,eye,at]=preset[i];
  controls.target.fromArray(at);
  camera.position.fromArray(eye).add(controls.target);camera.zoom=1;
  controls.update();resize();apply();describe(({2:11,3:10,5:12,6:13,7:8,8:16})[i]??-1);
  if(i===9){el("status").textContent="R03　/　PRINT";el("title").textContent="打印件 · 5 种 9 件"; el("copy").textContent="从上到下依次为雷达承力架、Nano 托板、四条上压条、电池托板与两条下压条。此视图隐藏了雷达的接触铝板、紧固件和其他部件。"}
}
function isolate(i){
  mode=0; resize();
  gap.value=0;
  entries.forEach((e,k)=>e[3].checked=k===i);
  apply();describe(i);
  document.querySelectorAll('nav button').forEach(b=>b.classList.remove('on'));
  const area=new T.Box3();
  groups.filter(g=>g.visible).forEach(g=>area.expandByObject(g,true));
  const center=area.getCenter(new T.Vector3());
  const radius=area.getBoundingSphere(new T.Sphere()).radius;
  controls.target.copy(center);
  camera.position.fromArray(i===11?[.28,-1,.1]:i===6||i===10?[-1,.87,-.6]:[1,1,.43]).add(center);
  camera.zoom=Math.min(camera.right,camera.top)/(radius*1.18);
  camera.updateProjectionMatrix();controls.update();draw();focus=true;
}
async function start(){
  const response=new Response(new Blob([Uint8Array.from(atob(el('payload').textContent),s=>s.charCodeAt(0))]).stream()
     .pipeThrough(new DecompressionStream('gzip')));
  const {scene:model}=await new GLTFLoader().parseAsync(await response.arrayBuffer(),'');
  groups=model.children;
  scene=new T.Scene();scene.add(model);
  renderer=new T.WebGLRenderer({alpha:true,antialias:true});
  renderer.setPixelRatio(Math.min(2,devicePixelRatio));
  stage.appendChild(renderer.domElement);
  const pmrem=new T.PMREMGenerator(renderer);
  scene.environment=pmrem.fromScene(new RoomEnvironment(),.03).texture;
  pmrem.dispose();
  scene.environmentIntensity=.88;
  const sun=new T.DirectionalLight(0xfff8f4,1.9);
  sun.position.set(.4,1,.48);scene.add(sun);
  camera=new T.OrthographicCamera(-1,1,1,-1,.001,10);
  controls=new OrbitControls(camera,renderer.domElement);
  controls.minZoom=.24;controls.maxZoom=38;
  controls.addEventListener('change',draw);
  entries.forEach((e,i)=>{
    const row=document.createElement('div');row.className='row';
    row.innerHTML='<input type="checkbox" checked id="c'+i+'"><label for="c'+i+'">'+e[0]+'</label><button>单看</button>';
    el('layers').appendChild(row);
    e[3]=row.firstChild;
    e[3].onchange=()=>{ if(i===10 && e[3].checked)gap.value=0; apply();describe(i); };
    row.lastChild.onclick=()=>isolate(i);
    groups.forEach(g=>{
      const id=parseInt(g.name,10);
      if(e[1].includes(id))g.userData={id,row:e[3],index:i};
    });
  });
  preset.forEach((e,i)=>{
    const b=document.createElement('button');b.textContent=e[0];b.onclick=()=>choose(i);el('views').appendChild(b);
  });
  let down;
  const canvas=renderer.domElement;
  canvas.addEventListener('pointerdown',e=>down=[e.clientX,e.clientY]);
  canvas.addEventListener('click',e=>{
    if(!down || Math.hypot(e.clientX-down[0],e.clientY-down[1])>5)return;
    const ray=new T.Raycaster();
    ray.setFromCamera({x:2*e.offsetX/stage.clientWidth-1,y:1-2*e.offsetY/stage.clientHeight},camera);
    const pick=ray.intersectObjects(groups.filter(g=>g.visible),true).find(hit=>hit.object.visible);
    if(!pick)return;
    let g=pick.object;
    while(g.parent!==model)g=g.parent;
    describe(g.userData.index);
  });
  el('reset').onclick=()=>choose(0);
  gap.oninput=()=>{const v=gap.value;if(mode!==4 || focus)choose(4);gap.value=v;apply()};
  new ResizeObserver(resize).observe(stage);
  choose(0);el('load').remove();
}
start().catch(err=>{el('load').textContent='无法载入，请使用支持 WebGL 2 的新版浏览器。';console.error(err)});
