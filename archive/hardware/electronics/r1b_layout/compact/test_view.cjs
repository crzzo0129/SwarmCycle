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
assert.equal(objects.length,JSON.parse(read('roundtrip.json')).parts+1)
for (const button of modes){
  button.onclick()
  assert.equal(button['aria-pressed'],'true')
  let expected={upper:'pdb',whole:'frame',lower:'pi',top:'pd',split:'pack'}[button.dataset.mode]
  assert(visible.some(o=>o.userData.group===expected))
  if(button.dataset.mode==='split')assert.equal(visible.find(o=>o.userData.group==='pdb').position.z,115)
  const has=g=>visible.some(o=>o.userData.group===g)
  const low=button.dataset.mode==='lower'
  for (const g of ['pd','pdb','wall','tray'])assert.equal(has(g),!low)
  for (const g of ['imu','can','pi','pack'])assert.equal(has(g),!['upper','top'].includes(button.dataset.mode))
  assert.equal(has('space'),button.dataset.mode==='top')
  assert.equal(ids.space.disabled,low)
  ids.space.checked=!ids.space.checked;ids.space.onchange()
  assert.equal(has('space'),!low&&ids.space.checked)
  console.log(button.dataset.mode,visible.length)
  for (const id of ['gauge','frame','wire']){
    const node=ids[id];node.checked=!node.checked;node.onchange()
    assert.equal(visible.some(o=>o.userData.group===id),node.checked)
  }
  ids.legend.children[0].onclick();ids.plus.onclick();ids.minus.onclick();ids.reset.onclick()
}
const drawer=read('plan.html').split('<script>')[1].split('</script>')[0]
run(drawer)
for (const [mode,match] of ['120','IMU','CANable'].entries()){
  run('show('+mode+')')
  assert(ids.drawing.innerHTML.includes(match))
}
console.log('Five CAD views and three plan views passed.')
