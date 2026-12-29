// Use the embedded Three.js math and geometry with a stub renderer. No browser or external data.
const fs = require('node:fs'), vm = require('node:vm'), path = require('node:path');
const {createHash} = require('node:crypto');
const assert = require('node:assert/strict');
const html = fs.readFileSync(path.join(__dirname,'index.html'),'utf8');
const report = JSON.parse(fs.readFileSync(path.join(__dirname,'check.json'),'utf8'));
const step = fs.readFileSync(path.join(__dirname,report.export.file));
assert.equal(createHash('sha256').update(step).digest('hex'), report.sha256);
assert.equal(report.export.file,'SwarmCycle_Electronics.step');
assert(html.includes('<title>SwarmCycle · 电子总装</title>'));
for(const [,href] of html.matchAll(/href="([^"]+)"/g)){
  if(!href.startsWith('#')) assert(fs.existsSync(path.resolve(__dirname,href)), href);
}
const scripts = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m=>m[1]);
class Element {
  children=[];dataset={};style={};clientWidth=870;clientHeight=560;parentElement={};
  prepend(){} remove(){} addEventListener(){} append(...args){this.children.push(...args)}
  replaceChildren(){this.children=[]} setAttribute(k,v){this[k]=String(v)}
}
const ids={},btns=['overview','whole','power','primary','battery','canable'].map(scene=>Object.assign(new Element(),{dataset:{scene}}));
const document={getElementById:id=>ids[id]??=new Element(),createElement:()=>new Element(),querySelectorAll:()=>btns};
document.getElementById("model").textContent=html.split('id="model">')[1].split('</script>')[0];
const ctx=vm.createContext({console,document,location:{hash:''},addEventListener(){},ResizeObserver:class{observe(){}}});
let nextFrame;
Object.assign(ctx,{performance:{now:()=>1000},requestAnimationFrame:fn=>(nextFrame=fn,1),cancelAnimationFrame:()=>{nextFrame=null}});
const run=code=>vm.runInContext(code,ctx);
ctx.window=ctx;
run(scripts[0]);
let visible=[];
ctx.THREE.WebGLRenderer=class{
 domElement=new Element()
 setSize(){} setPixelRatio(){}
 render(s,c){
  s.updateMatrixWorld();
  visible=s.children.filter(o=>o.visible&&o.isMesh);
  assert(c.projectionMatrix.elements.every(Number.isFinite));
 }
};
run(scripts[1]);
const count=g=>visible.filter(o=>o.userData.g===g).length;
const has=n=>visible.some(o=>o.userData.d.n===n);
assert(run('!!renderer'));
const total=report.solids_or_sets;
assert.equal(run('parts.length'),total);
assert(run('parts.every(o=>!!groups[o.userData.g])'));
assert(!run("parts.some(o=>/^(Band |Battery keeper |Battery tapped strip )/.test(o.userData.d.n)||['PIST','PIAD'].includes(o.userData.d.id))"));
assert(html.includes('href="SwarmCycle_Electronics.step"')&&html.includes('href="../../../index.html"'));
assert(html.includes('href="../../solidworks/整车/SwarmCycle.SLDASM"'));
assert(count('rail')===2&&count('bolt')===4&&count('nut')===4);
assert(count('pack')===2&&count('drawer')===1&&count('gate')===0&&count('frame')===0);
for(const m of btns.map(b=>b.dataset.scene)){
 run("view('"+m+"')");
 assert(visible.length>0);
 console.log(m,visible.length);
 for(const b of ids.legend.children){b.onclick();b.onclick()}
 ids.side.onclick();ids.plan.onclick();ids.reset.onclick();
 if(m==='whole'){
  assert(has('R02')&&!has('MF-047'));
  ids.lid.checked=true;ids.lid.oninput();assert(has('MF-047'));assert.equal(count('lid'),9);
  for(const key of ['gauges','shelf','magw','around']){ids[key].checked=true;ids[key].oninput()}
  assert.equal(visible.length,total);
 }
 if(m==='power')for(const g of ['dd','mks','mag','buck'])assert(count(g)>0);
 if(m==='canable'){
  assert.equal(visible.length,25);
  assert.equal(count('cup'),1);assert.equal(count('clow'),1);
  assert.equal(count('cpad'),8);assert.equal(count('cfast'),8);
  ids.explode.onclick();
  assert.equal(visible.find(o=>o.userData.g==='cup').position.z,11);
  assert.equal(visible.find(o=>o.userData.g==='clow').position.z,-11);
  ids.gauges.checked=true;ids.gauges.oninput();
  assert.equal(count('gauge'),2);
  ids.stack.onclick();assert(visible.every(o=>o.position.length()===0));
 }
 if(m==='primary'){
  assert(has('R02')&&has('Pi 5 PCB')&&count('board')>0);
  for(const [group,code,qty] of [['rail','RB-RA',2],['bolt','RB-PIS',4],['nut','RB-PIN',4],['fork','RB-R02',1]]){
   assert.equal(count(group),qty);
   assert(visible.filter(o=>o.userData.g===group).every(o=>o.userData.d.id===code));
  }
  const layers=['nut','pi','rail','board','fork','bolt'].map(g=>visible.find(o=>o.userData.g===g).position.y);
  assert(layers.every((n,i)=>!i||n>layers[i-1]));
  ids.stack.onclick();assert(visible.every(o=>o.position.length()===0));
  ids.stock.checked=false;ids.stock.oninput();assert(!has('R02'));
  ids.explode.onclick();assert(visible.find(o=>o.userData.g==='bolt').position.y>0);
 }
}
function x(g){return visible.find(o=>o.userData.g===g).position.x}
run("view('battery')");
const originalSpan=run('span');
for(let n=0;n<=250;n++){
 ids.slide.value=n;ids.slide.oninput();
 assert.equal(count('bolts'),n<15?4:0);
 assert.equal(count('gate'),n<65?1:0);
 assert.equal(count('inserts'),4);assert.equal(x('inserts'),0);
 assert.equal(count('roots'),9);
 if(n<15)assert.equal(x('bolts'),n);
 if(n<65){
  assert.equal(x('gate'),Math.min(10,Math.max(0,n-15)));
  assert.equal(Math.abs(visible.find(o=>o.userData.g==='gate').position.z),Math.min(40,Math.max(0,n-25)));
 }
 assert.equal(x('drawer'),Math.min(135,Math.max(n-65,0)));
 assert.equal(x('pack'),Math.max(n-65,0));assert.equal(x('roots'),x('pack'));
 assert.equal(run('span'),originalSpan);
}
ids.closed.onclick();assert(count('bolts')===4);
ids.play.onclick();nextFrame(9000);assert.equal(x('pack'),185);
ids.play.onclick();nextFrame(9000);assert.equal(x('pack'),0);
ids.open.onclick();assert.equal(count('gate'),0);
ids.fully.onclick();assert.equal(x('drawer'),135);
ids.free.onclick();assert.equal(x('pack')-x('drawer'),50);
ids.play.onclick();run("view('overview')");assert.equal(nextFrame,null);
assert(visible.every(o=>o.position.length()===0));
console.log('Passed: complete model, 6 views, 4 feeds, stack, full 251-step sweep and playback');
let pixels;
Element.prototype.getContext=function(){
 return {
  createImageData:(w,h)=>({width:w,height:h,data:new Uint8ClampedArray(w*h*4)}),
  putImageData:image=>{pixels=image}
 };
};
run("renderer=softwareRenderer();renderer.setSize(420,280);view('primary')");
assert(pixels.data.some(x=>x>0));
ids.stack.onclick();
run("view('battery')");ids.fully.onclick();
assert(pixels.data.some(x=>x>0));
run("view('canable')");
assert(pixels.data.some(x=>x>0));
const explodedPixels = pixels.data.slice();
ids.stack.onclick();
assert(pixels.data.some((x,i)=>x!==explodedPixels[i]));
console.log("Passed: software renderer with production meshes");
