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
const ids={}, modes=['upper','whole','lower','top','split','motor'].map(mode=>Object.assign(new Element(),{dataset:{mode}}))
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

const has=g=>visible.some(o=>o.userData.group===g)
const group=g=>objects.filter(o=>o.userData.group===g)
assert(has('gate')&&has('bolts')&&has('keeper'))
assert.equal(group('bolts').length,4)
assert.equal(group('keeper').length,4)
assert.equal(group('dockfix').length,16)
for(const button of modes){
  button.onclick()
  const mode=button.dataset.mode
  assert.equal(button['aria-pressed'],'true')
  assert.equal(has('rim'),['top','split','whole'].includes(mode))
  assert.equal(has('tray'),mode==='top')
  assert.equal(has('gate'),['whole','split','top'].includes(mode))
  for(const o of objects)assert.equal(o.position.lengthSq(),0)
  if(mode==='whole'){
    for(const n of [0,10,15,20,25,57,64,65,66,140,200,24,0]){
      ids.slide.value=n;ids.slide.oninput()
      assert.equal(has('gate'),n<65)
      assert.equal(has('bolts'),n<15)
      assert.equal(has('keeper'),true)
      for(const p of objects){
        const g=p.userData.group
        assert.equal(p.position.x,g==='bolts'?Math.min(n,15):g==='gate'?Math.max(0,Math.min(10,n-15)):['pack','exit'].includes(g)?Math.max(0,n-65):0)
        assert.equal(p.position.z+0,g==='gate'?0-Math.max(0,Math.min(40,n-25)):0)
      }
      if(n===200)assert.equal(ids.dist.textContent,'托盘抽出 135 mm')
      ids.frame.checked=!ids.frame.checked;ids.frame.onchange()
      assert.equal(has('gate'),n<65)
    }
  }
  if(mode==='upper')for(const g of ['pfix','cfix','ifix','dfix','pi'])assert(has(g))
  if(mode==='motor')assert(has('motorfix')&&has('drive'))
  if(mode==='lower')for(const g of ['dd','mks','mag','buck'])assert(has(g))
  if(mode==='top')assert.equal(visible.length,objects.length)
  for(const id of ['wire','rim','space']){
    ids[id].checked=!ids[id].checked;ids[id].onchange()
    assert.equal(has(id==='space'?'tray':id),ids[id].checked)
  }
  ids.legend.children[0].onclick();ids.plus.onclick();ids.minus.onclick();ids.reset.onclick()
  console.log(mode,visible.length)
}
const results=JSON.parse(read('fit.json'))
assert.equal(results.battery.tray_stop_gap_mm,.4)
for(const r of Object.values(results.battery.rear_stops))assert.equal(r.gap_mm,.25)
for(const r of Object.values({...results.interference_mm3,...results.battery.tests_mm3}))assert.equal(r.length,0)
assert.equal(Object.keys(JSON.parse(read('parts.json'))).length,20)
console.log('Six views, removal order, retention and parts checks passed.')
