// Run with Node from project root. Use the embedded Three.js geometry, stub the GPU.
const fs = require('node:fs'), vm = require('node:vm'), path = require('node:path')
const assert = require('node:assert/strict')
const read = file=>fs.readFileSync(path.join(__dirname,file),'utf8')
class Element {
  dataset={}; style={}; children=[]; clientWidth=725; clientHeight=440
  prepend(){} append(...args){this.children.push(...args)}
  appendChild(el){this.children.push(el);return el}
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
assert.equal(objects.filter(o=>!o.userData.label.startsWith('D23:')).length,JSON.parse(read('roundtrip.json')).parts)
for (const button of modes){
  button.onclick()
  assert.equal(button['aria-pressed'],'true')
  const has=g=>visible.some(o=>o.userData.group===g)
  const mode=button.dataset.mode
  assert.equal(has('rim'),mode!=='lower')
  assert.equal(objects.filter(o=>o.userData.group==='rim').length,1)
  assert(!objects.some(o=>o.userData.label.includes('Spacer')))
  for(const g of ['pdb','imu','can'])assert.equal(has(g),mode!=='upper')
  for(const g of ['pd','pi'])assert.equal(has(g),mode!=='upper')
  for(const g of ['pack','exit'])assert.equal(has(g),mode!=='upper')
  assert.equal(ids.slidebar.hidden,mode!=='whole')
  if(mode==='whole'){
    for(const dist of [1,65,135,0]){
      ids.slide.value=dist;ids.slide.oninput()
      for(const p of objects)assert.equal(p.position.x,['pack','exit'].includes(p.userData.group)?dist:0)
      assert.equal(ids.dist.textContent,dist+' mm')
    }
  }
  assert.equal(has('tray'),['whole','top'].includes(mode))
  assert.equal(has('support'),has('tray'))
  assert.equal(has('lead'),ids.gauge.checked)
  for(const g of ['dd','mks','mag','buck'])assert.equal(has(g),ids.gauge.checked&&mode!=='upper')
  for(const g of ['frame','drive','arm'])assert.equal(has(g),ids.frame.checked)
  ids.space.checked=!ids.space.checked;ids.space.onchange()
  assert.equal(has('tray'),ids.space.checked)
  assert.equal(has('support'),ids.space.checked)
  console.log(button.dataset.mode,visible.length)
  for (const id of ['gauge','frame','wire','rim']){
    const node=ids[id];node.checked=!node.checked;node.onchange()
    assert.equal(visible.some(o=>o.userData.group===id),node.checked)
  }
  ids.legend.children[0].onclick();ids.plus.onclick();ids.minus.onclick();ids.reset.onclick()
}
console.log('Five CAD views and sliding parts passed.')
const map = read('mounting.html').match(/<script>([\s\S]*?)<\/script>/)[1]
run(map)
const sections = ['四个板孔','两条实心托条','两座能贴合','保留安装位置','两组孔位对齐','四角有固定']
assert.equal(ids.nav.children.length,sections.length)
for(const [i,label] of sections.entries()){
  ids.nav.children[i].onclick()
  assert(ids.note.innerHTML.includes(label))
  assert.equal(ids.nav.children.filter(btn=>btn['aria-pressed']==='true').length,1)
  assert(ids.fig.innerHTML.includes('<svg'))
  assert(!/(NaN|undefined)/.test(ids.fig.innerHTML))
}
const results=JSON.parse(read('mounts.json'))
assert.equal(results.step_leaves,JSON.parse(read('roundtrip.json')).parts)
assert.equal(results.pdb.length,4)
assert(results.pdb.every(x=>x.support_filled===1))
assert.equal(results.pdb.filter(x=>x.disc_backed===1).length,2)
assert.equal(results.pdb.filter(x=>x.disc_backed===0).length,1)
console.log('Six mounting diagrams and power board annotations passed.')
