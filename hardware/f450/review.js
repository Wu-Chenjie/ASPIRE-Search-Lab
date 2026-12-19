import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';

const el=id=>document.getElementById(id);
const stage=el('stage');
const entries=[
  ['机架与层板',[1,2,7], '电机对角距 450 mm。前红后白，正 X 指向 D435i。雷达和机载电脑的载荷经四根支柱传到上板。'],
  ['2212 电机与电调',[3,4], '四路电调沿臂固定。图示按 ArduCopter Quad X 编号，俯视右前、左后逆时针，左前、右后顺时针。'],
  ['9450 双叶桨',[5], '240 mm 桨径，127 mm 名义螺距。翼型与扭角为工程近似，禁止按此模型制造飞行桨。'],
  ['弧形桨保',[6], '每个防护弧覆盖 214°，内半径 132 mm。桨尖静态径向余量 12 mm，内侧开口。'],
  ['Livox MID-360',[8], '顶部正装，M12 向后。分线连接稳压 12 V 和 Jetson RJ45。光心在分电板上方约 169 mm。'],
  ['Pixhawk 与接收机',[9,10], '飞控独立减振，箭头朝前。POWER 接电源模块，TELEM2 经 3.3 V 串口适配器到 Jetson，接收机接 RC IN。'],
  ['Jetson Nano B01',[11], 'I/O 朝后。J48 跳接，J25 接独立 5 V 电源。USB 分别接深度相机和两个串口适配器。'],
  ['RealSense D435i',[12], '前置下俯 15°，后侧 M3 孔距 45 mm。USB 3 数据线固定在计算托板左缘。'],
  ['高脚架',[13], '双碳管滑橇，横向中心距 236 mm。泡棉触地面距主分电板约 181 mm。'],
  ['4S 电池与供电',[14,15], '按 136 × 42 × 29.5 mm 电池占位。电流模块在分电前，机载电脑、雷达及光流分别稳压。'],
  ['线束与适配器',[16], '蓝色网线接 RJ45，黑粗线接 USB 3，紫色下行线接光流 FC，橙色短线连接 ALT 与测距头。'],
  ['下视光流与测距',[17,18,19], '匿名 V4 采用泡棉安装，镜头向下。TFmini-S 独立接 ALT，FC 经电平匹配的串口适配器送 Jetson。']
];
const preset=[
 ['整机',[1.42,.61,.67],[0,.01,0],.82,.56],
 ['俯视',[0,1,.00001],[0,0,0],.68,.68],
 ['机腹',[.37,-1,.32],[0,-.048,0],.31,.25],
 ['接线',[-1,.34,-.45],[-.026,.054,0],.40,.32],
 ['分层',[1.3,.74,.73],[0,.067,0],.81,.83]
];
let scene,controls,camera,renderer,groups,mode=0,focus=false;
const home=el('copy').textContent;
const gap=el('gap');
const shift={3:-.027,4:.035,5:.102,6:.002,7:.176,8:.224,9:.012,10:0,11:.095,12:-.024,13:-.13,14:-.091,15:0,17:-.159,18:-.186,19:-.186};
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
    if(id===1){
      const tray=g.children.find(o=>o.name.startsWith('Compute'));
      tray.position.y=.074+.062*factor;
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
  entries.forEach(e=>e[3].checked=true);
  gap.value=i===4?100:0;
  const [,eye,at]=preset[i];
  controls.target.fromArray(at);
  camera.position.fromArray(eye).add(controls.target);camera.zoom=1;
  controls.update();resize();apply();describe(i===2?11:i===3?10:-1);
}
function isolate(i){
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
    const pick=ray.intersectObjects(groups.filter(g=>g.visible),true)[0];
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
