// Use the embedded Three.js math and geometry with a stub renderer. No browser or external data.
const fs = require('node:fs'), vm = require('node:vm'), path = require('node:path');
const assert = require('node:assert/strict');
const html = fs.readFileSync(path.join(__dirname,'assembly.html'),'utf8');
const scripts = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m=>m[1]);
class Element {
  children=[];dataset={};style={};clientWidth=870;clientHeight=560;parentElement={};
  prepend(){} remove(){} addEventListener(){} append(...args){this.children.push(...args)}
  replaceChildren(){this.children=[]} setAttribute(k,v){this[k]=String(v)}
}
const ids={},btns=['overview','whole','power','standard','trial'].map(scene=>Object.assign(new Element(),{dataset:{scene}}));
const document={getElementById:id=>ids[id]??=new Element(),createElement:()=>new Element(),querySelectorAll:()=>btns};
document.getElementById("model").textContent=html.split('id="model">')[1].split('</script>')[0];
const ctx=vm.createContext({console,document,location:{hash:''},addEventListener(){},ResizeObserver:class{observe(){}}});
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
assert(visible.length>0 && visible.every(o=>o.userData.d.a==='A06'));
assert.equal(count('hardware'),30);assert(!count('nut'));
run("for(const id of ['gauges','shelf','cables','magw'])$(id).checked=true;layout()");
assert.equal(new Set(visible.map(o=>o.userData.d.id)).size,36);
for(const m of btns.map(b=>b.dataset.scene)){
 run("view('"+m+"')");
 assert(visible.length>0);
 assert(run("parts.filter(o=>o.visible).every(o=>!!groups[o.userData.g])"));
 console.log(m,visible.length);
 for(const b of ids.legend.children){b.onclick();b.onclick()}
 ids.side.onclick();ids.plan.onclick();ids.reset.onclick();
 if(m==='whole'){
  assert(has('R02')&&!has('MF-047'));
  ids.lid.checked=true;ids.lid.oninput();assert(has('MF-047'));assert.equal(count('lid'),9);
 }
 if(m==='power')for(const g of ['dd','mks','mag','buck'])assert(count(g)>0);
 if(m==='standard')assert(count('hardware')===30&&!count('nut'));
}
assert.equal(count('nut'),16);assert.equal(count('washer'),24);assert.equal(count('bolt'),4);
assert.equal(count('hardware'),0);
ids.stock.checked=true;ids.spread.value=100;ids.spread.oninput();
assert(has('R02'));assert.equal(visible.length,112);
assert(visible.find(o=>o.userData.g==='bolt').position.y>0);
ids.spread.value=0;ids.spread.oninput();assert(visible.every(o=>o.position.y===0));
run("view('overview')");assert.equal(count('hardware'),30);assert(!count('nut'));
run("renderer=null;view('trial')");assert(!ids.still.hidden&&ids.still.src.startsWith('data:image/png;'));
console.log('Passed: A06, 5 presets, 4 feeds, 3D stack, fork and fallback');
