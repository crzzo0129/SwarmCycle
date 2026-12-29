// Run with Node from project root. Use the embedded Three.js geometry, stub the GPU.
const fs = require('node:fs'), vm = require('node:vm'), path = require('node:path')
const assert = require('node:assert/strict')
const read = file=>fs.readFileSync(path.join(__dirname,file),'utf8')
class Element {
  dataset={}; style={}; children=[]; clientWidth=725; clientHeight=440
  prepend(){} append(...args){this.children.push(...args)}
  replaceChildren(){this.children=[]}
  setAttribute(key,v){this[key]=String(v)}
  addEventListener(){}
}
const ids={}, modes=['upper','whole','lower','top','split'].map(mode=>Object.assign(new Element(),{dataset:{mode}}))
const document={getElementById:id=>ids[id]??=new Element(),createElement:()=>new Element(),querySelectorAll:()=>modes}
const context=vm.createContext({console, document,devicePixelRatio:1,ResizeObserver:class {observe(){}}})
const run=code=>vm.runInContext(code,context)
const scripts=[...read('index.html').matchAll(/<script>([\s\S]*?)<\/script>/g)]
run(scripts[0][1])
let objects=[],visible=[]
context.THREE.WebGLRenderer=class{
  domElement=new Element()
  setSize(){} setPixelRatio(){}
  render(scene,cam){
    scene.updateMatrixWorld()
    objects=scene.children.find(o=>o.isGroup).children
    visible=objects.filter(p=>p.visible)
    assert(cam.projectionMatrix.elements.every(Number.isFinite))
  }
}
run(scripts[1][1])
assert.equal(objects.filter(o=>!o.userData.label.startsWith('D23:')).length,JSON.parse(read('roundtrip.json')).parts+1)
for (const button of modes){
  button.onclick()
  assert.equal(button['aria-pressed'],'true')
  const has=g=>visible.some(o=>o.userData.group===g)
  const mode=button.dataset.mode
  for(const g of ['pdb','pd','imu','can','pi'])assert.equal(has(g),!['upper','top'].includes(mode))
  for(const g of ['pack','exit'])assert.equal(has(g),mode!=='top')
  assert.equal(ids.slidebar.hidden,mode!=='whole')
  if(mode==='whole'){
    for(const dist of [1,65,135,0]){
      ids.slide.value=dist;ids.slide.oninput()
      for(const p of objects)assert.equal(p.position.x,['pack','exit'].includes(p.userData.group)?dist:0)
      assert.equal(ids.dist.textContent,dist+' mm')
    }
  }
  if(mode==='upper')assert.equal(visible.length,14)
  assert.equal(has('tray'),['whole','top'].includes(mode))
  assert.equal(has('space'),mode==='top')
  for(const g of ['lead','dd','mks','mag','buck'])assert.equal(has(g),ids.gauge.checked)
  for(const g of ['frame','drive','arm'])assert.equal(has(g),ids.frame.checked)
  ids.space.checked=!ids.space.checked;ids.space.onchange()
  assert.equal(has('space'),ids.space.checked)
  console.log(button.dataset.mode,visible.length)
  for (const id of ['gauge','frame','wire']){
    const node=ids[id];node.checked=!node.checked;node.onchange()
    assert.equal(visible.some(o=>o.userData.group===id),node.checked)
  }
  ids.legend.children[0].onclick();ids.plus.onclick();ids.minus.onclick();ids.reset.onclick()
}
console.log('Five CAD views and sliding parts passed.')
