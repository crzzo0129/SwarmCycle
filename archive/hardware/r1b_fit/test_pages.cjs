// Offline smoke test for UI logic. No browser, network or WebGL needed.
const fs = require('node:fs'), path = require('node:path'), vm = require('node:vm');
const assert = require('node:assert/strict');
class Element {
  constructor(attributes='') {
    this.attrs = Object.fromEntries([...attributes.matchAll(/([\w-]+)="([^"]*)"/g)].map(m=>[m[1],m[2]]));
    this.value = this.attrs.value ?? '';
    this.dataset = {view:this.attrs['data-view']};
    this.checked = /\bchecked\b/.test(attributes);
    this.style={}; this.classList=new Set(); this.events={}; this.children=[];
    this.clientWidth=1100; this.clientHeight=830;
  }
  get valueAsNumber(){return Number(this.value)}
  getContext(){return {createRadialGradient(){return {addColorStop(){}}},fillRect(){}}}
  append(...items){ this.children.push(...items) }
  appendChild(item){ this.append(item) }
  replaceChildren(...items){ this.children=items }
  setAttribute(k,v){ this.attrs[k]=String(v) }
  getAttribute(k){return this.attrs[k]}
  addEventListener(k,f){ (this.events[k]??=[]).push(f) }
  dispatchEvent(e){ (this.events[e.type]??[]).forEach(f=>f({target:this})) }
}
function page(file){
  const html=fs.readFileSync(path.join(__dirname,file),'utf8');
  const nodes={}, buttons=[];
  for(const m of html.split('<script>')[0].matchAll(/<([\w-]+)\b([^>]+)?>/g)){
    const obj=new Element(m[2]);
    if(obj.attrs.id)nodes['#'+obj.attrs.id]=obj;
    if(m[1]==='button')buttons.push(obj);
    if(['thead','tbody'].includes(m[1]))nodes[m[1]]=obj;
    if(obj.attrs.class)nodes['.'+obj.attrs.class]=obj;
    if(m[1]==='a')assert.ok(fs.existsSync(path.join(__dirname,obj.attrs.href)),obj.attrs.href);
  }
  const sel=k=>{assert.ok(nodes[k],k);return nodes[k]};
  const document={querySelector:sel,getElementById:k=>sel('#'+k),
    querySelectorAll:k=>k==='button'?buttons:buttons.filter(b=>b.dataset.view),
    createElement:()=>new Element(),documentElement:new Element()};
  const ctx=vm.createContext({document,Event,console,window:{devicePixelRatio:1},devicePixelRatio:1,ResizeObserver:class { observe(){} }});
  const run=code=>vm.runInContext(code,ctx,{filename:file,displayErrors:false});
  const scripts=[...html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
  for(const [,code] of scripts){
    run(code);
    if(ctx.THREE)ctx.THREE.WebGLRenderer=class { setSize(){} setPixelRatio(){} render(){} };
  }
  return {sel,buttons,run};
}
{
  const {buttons,sel}=page('inventory.html');
  for(const [i,num] of [120,16,2,106,16].entries()){
    buttons[i].onclick();
    assert.equal(sel('tbody').children.length,num);
  }
  buttons[2].onclick();sel('#query').value='40T';sel('#query').oninput();
  assert.equal(sel('tbody').children.length,1);
}
{
  const {sel,run}=page('index.html');
  assert.equal(run('objects.length'),259);
  assert.ok(run('objects.every(o=>o.geometry.boundingBox.min.toArray().every(Number.isFinite))'));
  assert.equal(sel('#total-mass').textContent,'5.29 kg');
  sel('#tire').onclick();
  assert.ok(run('groupObjects.wheel.visible && !groupObjects.frame.visible && !markers.visible'));
  assert.ok(run("objects.find(o=>o.userData.name.startsWith('W0 ')).geometry.hasAttribute('rubber')"));
  sel('#tire').onclick();
  assert.ok(run('groupObjects.frame.visible && markers.visible'));
  sel('#electronics').onclick();
  assert.ok(run('groupObjects.rack.visible && !groupObjects.roof.visible && groupObjects.mag4.visible'));
  sel('#slide').onclick();
  assert.equal(run('groupObjects.drawer.position.x'),135);
  assert.equal(run('objects.filter(o=>!o.visible).length'),2);
  sel('#fit').onclick();
  assert.equal(run('groupObjects.drawer.position.x'),0);
  assert.ok(run('objects.every(o=>o.visible && o.parent.visible)'));
  sel('#hatch').onclick();assert.equal(run('groupObjects.door.visible'),false);
  sel('#inspect').onclick();assert.equal(run('groupObjects.mag4.visible'),false);
  sel('#yaw').value='30';sel('#yaw').dispatchEvent(new Event('input'));
  assert.ok(Math.abs(run('groupObjects.rearHead.rotation.z')-Math.PI/6)<1e-9);
  sel('#explode').value='70';sel('#explode').dispatchEvent(new Event('input'));
  assert.ok(run('groupObjects.roof.position.z>70'));
  sel('#battery-mass').value='308';sel('#battery-mass').dispatchEvent(new Event('input'));
  assert.equal(sel('#total-mass').textContent,'5.39 kg');
}
{
  const {sel,run}=page('wheel/crown.html');
  const profile=JSON.parse(fs.readFileSync(path.join(__dirname,'wheel/reference/audit.json'),'utf8')).tire;
  for(const row of profile.poses){
    sel('#tilt').value=row.roll_deg;sel('#tilt').oninput();
    assert.equal(sel('#height').textContent,row.axle_height_mm.toFixed(2));
    assert.equal(sel('#offset').textContent,Math.abs(row.tire_y_mm).toFixed(2));
    assert.ok(Math.abs(run('group.position.z')-row.step_height_mm)<.0001);
  }
  sel('#zero').onclick();assert.equal(sel('#height').textContent,'76.00');
  sel('#bare').onclick();assert.ok(run('!hub.visible && tire.geometry.drawRange.count===data.wheel.tireIndices'));
  sel('#pattern').onclick();assert.equal(run('tire.material.userData.showTread.value'),0);
}
console.log('PASS: 3 offline pages, local links, filters, 259 meshes, controls, mass and 63 tire poses.');
