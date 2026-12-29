// Optional cover refresh after a geometry export. Requires Playwright and Chromium.
// Run node hardware/scripts/portal/render_cover.cjs before rebuilding the portal.
const fs = require('node:fs');
const path = require('node:path');
const {chromium} = require('playwright');
const hw = path.resolve(__dirname, '../..');

function render(expected) {
  const T = THREE;
  const scene = new T.Scene();
  const robot = window.createSwarmCycle(T);
  if (robot.children.length !== expected) throw Error('Assembly instance count changed');
  scene.add(robot);
  const renderer = new T.WebGLRenderer({alpha:true, antialias:true, preserveDrawingBuffer:true});
  renderer.setSize(1040, 1040);
  renderer.setClearColor(0, 0);
  renderer.toneMapping = T.ACESFilmicToneMapping;
  renderer.toneMappingExposure = .87;
  renderer.outputColorSpace = T.SRGBColorSpace;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;

  const target = new T.Box3().setFromObject(robot, true).getCenter(new T.Vector3());
  const camera = new T.OrthographicCamera(-210, 210, 210, -210, 100, 2200);
  camera.up.set(0, 0, 1);
  const view = new T.Vector3(Math.cos(-.74), Math.sin(-.74), .27).normalize();
  camera.position.copy(target).addScaledVector(view, 1300);
  camera.lookAt(target);
  camera.updateMatrixWorld(true);

  const sky = new T.HemisphereLight(0xeff7ff, 0xe6efff, .78);
  sky.position.set(0, 0, 1000);
  scene.add(sky);
  for (const [offset, color, power, shadow] of [
    [[220, -640, 890], 0xfff9f0, 3.25, true],
    [[-540, 350, 420], 0xd7edff, 2.35, false],
    [[450, 180, 140], 0xe1efff, .62, false],
  ]) {
    const lamp = new T.DirectionalLight(color, power);
    lamp.position.copy(target).add(new T.Vector3(...offset));
    lamp.target.position.copy(target);
    if (shadow) {
      lamp.castShadow = true;
      lamp.shadow.mapSize.set(4096, 4096);
      Object.assign(lamp.shadow.camera, {left:-250, right:250, top:250, bottom:-250, near:100, far:2100});
      lamp.shadow.camera.updateProjectionMatrix();
      Object.assign(lamp.shadow, {normalBias:.26, bias:-.000098, radius:3});
    }
    scene.add(lamp, lamp.target);
  }

  // Fit the projected silhouette, keeping SW colours and the complete part geometry.
  const frame = new T.Box3(), p = new T.Vector3(), m = new T.Matrix4();
  for (const mesh of robot.children) {
    Object.assign(mesh.material, {roughness:.48, metalness:.17, envMapIntensity:.3});
    mesh.castShadow = mesh.receiveShadow = true;
    const a = mesh.geometry.attributes.position;
    m.multiplyMatrices(camera.matrixWorldInverse, mesh.matrixWorld);
    for (let i = 0; i < a.count; i++) frame.expandByPoint(p.fromBufferAttribute(a, i).applyMatrix4(m));
  }
  const size = frame.getSize(p);
  const u = Math.max(size.x, size.y) * .5 / .975;
  const center = frame.getCenter(p);
  Object.assign(camera, {left:center.x-u, right:center.x+u, top:center.y+u, bottom:center.y-u});
  camera.updateProjectionMatrix();

  const studio = new T.Scene();
  studio.background = new T.Color(0x949cb1);
  for (const [x, y, z, i] of [[1.2,1.2,-.35,3], [.1,-.5,.95,2.7], [-1,.2,.2,1.4], [.3,-.7,-1,1]]) {
    const softbox = new T.Mesh(new T.PlaneGeometry(1.4, 2),
      new T.MeshBasicMaterial({color:new T.Color(i, i*.99, i*.95)}));
    softbox.position.set(x, y, z);
    softbox.lookAt(0, 0, 0);
    studio.add(softbox);
  }
  scene.environment = new T.PMREMGenerator(renderer).fromScene(studio, .06).texture;
  renderer.render(scene, camera);
  return renderer.domElement.toDataURL('image/png').split(',')[1];
}

(async () => {
  const browser = await chromium.launch({
    executablePath:process.env.CHROME_PATH || undefined,
    args:['--enable-unsafe-swiftshader', '--disable-background-networking']
  });
  try {
    const page = await browser.newPage();
    await page.addScriptTag({path:path.join(hw, 'scripts/viewer_lib/three.min.js')});
    await page.addScriptTag({path:path.join(hw, 'cad/SwarmCycle.js')});
    const report = JSON.parse(fs.readFileSync(path.join(hw, 'solidworks/整车/整车校核.json'), 'utf8'));
    const png = await page.evaluate(render, report.instances);
    fs.writeFileSync(path.join(__dirname, 'robot.png'), Buffer.from(png, 'base64'));
  } finally {
    await browser.close();
  }
})();
