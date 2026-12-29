// Run with Node.js after rebuilding the demos. Exercise the local scripts using
// the embedded Three.js scene graph and geometry without allocating a WebGL context.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

class Element {
  children = [];
  dataset = {};
  style = {};
  checked = true;
  value = 50;
  clientWidth = 900;
  clientHeight = 630;
  classList = {add(){}, remove(){}, toggle(){}};
  getContext() { return {fillRect(){}, strokeRect(){}, fillText(){}}; }
  addEventListener() {}
  appendChild(el) { this.children.push(el); }
  setAttribute(k, v) { this[k] = v; }
  set innerHTML(value) { this.children = []; }
  click() { this.onclick({target: this}); }
}

function verifyAssembly({THREE, SwarmCycleDemo}) {
  const {root} = SwarmCycleDemo.create();
  root.updateMatrixWorld(true);
  const bounds = key => new THREE.Box3().setFromObject(root.getObjectByName(key), true);
  const wheel = root.getObjectByName('wheel');
  const wheelZ = bounds('wheel').min.z;
  assert(Math.abs(wheelZ) < .5, 'Wheel should touch the ground');
  const positions = wheel.geometry.attributes.position;
  for (let i = 0; i < positions.count; i++) {
    assert(Math.hypot(positions.getX(i), positions.getZ(i)) <= SwarmCycleDemo.wheelRadius + .2,
           'A decimated wheel vertex would pass through the ground while rolling');
  }
  assert(Math.abs(bounds('frame').max.x - SwarmCycleDemo.frontExtent) < .5);
  assert(Math.abs(bounds('cover').max.z - SwarmCycleDemo.deckHeight) < .5);
  assert(Math.abs(bounds('frame').max.z - SwarmCycleDemo.topHeight) < .5);
  assert(Math.abs(bounds('magnet').min.x + SwarmCycleDemo.face) < .5);
  assert(bounds('left').min.y > 0 && bounds('right').max.y < 0);
}

function exercise(name, expected) {
  const folder = path.resolve(__dirname, '../../demos', name);
  const source = fs.readFileSync(path.join(folder, 'index.html'), 'utf8');
  const ids = Object.fromEntries(Array.from(source.matchAll(/ id="([^"]+)"/g), m => [m[1], new Element()]));
  const views = Array.from(source.matchAll(/ data-view="([^"]+)"/g),
                           m => Object.assign(new Element(), {dataset: {view: m[1]}}));
  const scenarios = () => Object.keys(ids).filter(k => k.startsWith('list-')).flatMap(k => ids[k].children);
  const document = {
    getElementById(id) { assert.ok(ids[id], id); return ids[id]; },
    createElement: () => new Element(),
    querySelectorAll: q => q === '.scenario-btn' ? scenarios() : views
  };
  let next, time = 1000, visible = 0, frames = 0;
  const ctx = vm.createContext({
    console, document, atob, performance: {now: () => time},
    requestAnimationFrame(fn) { next = fn; }, ResizeObserver: class {observe(){}}
  });
  ctx.window = ctx;
  class Renderer {
    domElement = new Element();
    shadowMap = {};
    setPixelRatio() {}
    setSize() {}
    render(scene, camera) {
      scene.updateMatrixWorld();
      visible = 0;
      scene.traverseVisible(obj => {
        assert(obj.matrixWorld.elements.every(Number.isFinite), obj.name + ' transform');
        if (obj.name === 'wheel') visible++;
      });
      assert(visible > 0);
      assert(camera.position.toArray().every(Number.isFinite));
      frames++;
    }
  }
  for (const [, asset, inline] of source.matchAll(/<script(?: src="([^"]+)")?>([\s\S]*?)<\/script>/g)) {
    const code = asset ? fs.readFileSync(path.resolve(folder, asset), 'utf8') : inline;
    vm.runInContext(code, ctx, {filename: asset || name});
    if (ctx.THREE) ctx.THREE.WebGLRenderer = Renderer;
  }
  verifyAssembly(ctx);
  const tick = () => next(time += 35);
  assert.equal(scenarios().length, expected);
  function run() {
    for (let i = 0; i < 6; i++) tick();
    assert(ids['badge-title'].textContent.length > 0);
  }
  for (const button of scenarios()) {
    button.click();
    run();
    for (const mode of ids['submode-bar']?.children || []) { mode.click(); run(); }
    for (const view of views) { view.click(); tick(); }
    ids['btn-play'].click(); tick();
    (ids['btn-reset'] || ids['btn-replay']).click(); tick();
    ids['btn-play'].click(); tick();
    if (ids['sl-steer']) {
      ids['sl-steer'].value = -32;
      ids['sl-steer'].oninput();
      tick();
      ids['chk-auto'].checked = true;
    }
    if (button.dataset.id === 'compare_both') assert.equal(visible, 32);
  }
  console.log(name, expected, 'scenarios,', frames, 'frames OK');
}

exercise('four_robot_demo', 10);
exercise('swarm_demo', 10);
exercise('zipper_demo', 4);
