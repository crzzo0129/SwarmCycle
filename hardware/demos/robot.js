// All scenarios use the same assembly as the single-vehicle viewer. Units are mm.
window.SwarmCycleDemo = (() => {
  'use strict';
  const wheelRadius = 76;
  const axleZ = 90;
  const groundZ = axleZ - wheelRadius;
  const dockZ = 295;
  const pivotX = -128;
  const face = 160;
  const deckZ = 327;
  const fastenerZ = 332;
  const flyY = 90;
  const flyZ = 186.556583;

  // Work in the CAD frame until the final translation to the scene floor.
  const axes = {
    frame: [0, 0, axleZ],
    cover: [0, 0, axleZ],
    wheel: [0, 0, axleZ],
    left: [0, flyY, flyZ],
    right: [0, -flyY, flyZ],
    hinge: [pivotX, 0, dockZ],
    magnet: [pivotX, 0, dockZ]
  };

  function batchFor(mesh) {
    const {group, code} = mesh.userData;
    if (code === 'MF-047') return 'cover';
    if ((group === 'A01' && code !== 'MF-007') || code === 'D20') return 'wheel';
    if (group === 'A04' || code === 'MF-037') {
      const center = new THREE.Box3().setFromObject(mesh).getCenter(new THREE.Vector3());
      return center.y > 0 ? 'left' : 'right';
    }
    if (group === 'A09') {
      if (code === 'MF-057A' || code === 'MF-057B') return 'hinge';
      if (/^(P34-|M3-|M4-08|MF-058A)/.test(code)) return 'magnet';
    }
    return 'frame';
  }

  // Merge once per moving assembly, then share geometry across up to 32 vehicles.
  // Bake each instance transform before merging, including mirrored CAD instances.
  function prepareGeometry() {
    const source = window.createSwarmCycle(THREE, true);
    source.updateMatrixWorld(true);
    const batches = {};
    for (const key of Object.keys(axes)) batches[key] = [];
    source.traverse(mesh => {
      if (mesh.isMesh) batches[batchFor(mesh)].push(mesh);
    });
    const output = {};
    for (const [key, parts] of Object.entries(batches)) {
      if (!parts.length) throw new Error('SwarmCycle 装配缺少运动组 ' + key);
      const count = parts.reduce((n, m) => n + (m.geometry.index || m.geometry.attributes.position).count, 0);
      const positions = new Float32Array(count * 3);
      const colors = new Float32Array(count * 3);
      let offset = 0;
      const center = new THREE.Vector3(...axes[key]);
      const v = new THREE.Vector3();
      for (const mesh of parts) {
        const {index, attributes} = mesh.geometry;
        const length = (index || attributes.position).count;
        const flip = mesh.matrixWorld.determinant() < 0;
        for (let i = 0; i < length; i++) {
          const j = flip ? i + 2 - 2 * (i % 3) : i;
          const vertex = index ? index.getX(j) : j;
          v.fromBufferAttribute(attributes.position, vertex).applyMatrix4(mesh.matrixWorld).sub(center);
          v.toArray(positions, offset);
          if (attributes.color) {
            v.fromBufferAttribute(attributes.color, vertex).toArray(colors, offset);
          } else {
            mesh.material.color.toArray(colors, offset);
          }
          offset += 3;
        }
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
      geo.computeVertexNormals();
      output[key] = geo;
    }
    return output;
  }

  let geometry;
  const colors = new Map();
  const original = new THREE.MeshStandardMaterial({vertexColors: true, roughness: .6, metalness: .12});
  function highlight(color) {
    if (!colors.has(color)) {
      colors.set(color, new THREE.MeshStandardMaterial({
        color, emissive: color, emissiveIntensity: .18, roughness: .56
      }));
    }
    return colors.get(color);
  }

  function create(coverColor) {
    geometry ??= prepareGeometry();
    const root = new THREE.Group();
    const body = new THREE.Group();
    body.position.z = wheelRadius;
    root.add(body);
    const parts = {};
    for (const [key, [x, y, z]] of Object.entries(axes)) {
      const part = new THREE.Mesh(geometry[key], original);
      part.name = key;
      part.position.set(x, y, z - axleZ);
      part.castShadow = true;
      part.receiveShadow = true;
      // Wheel angle is measured in the ground frame, independent of body pitch.
      if (key === 'wheel') {
        part.position.z = wheelRadius;
        root.add(part);
      } else {
        body.add(part);
      }
      parts[key] = part;
    }
    const cover = coverColor == null ? original : highlight(coverColor);
    return {
      root,
      setPose(x, y, heading, yaw, wheelDelta, locked,
              {pitch = 0, dt = 0, failed = false, active = false} = {}) {
        root.position.set(x, y, 0);
        root.rotation.z = heading;
        body.rotation.y = pitch;
        parts.hinge.rotation.z = parts.magnet.rotation.z = yaw;
        parts.hinge.material = highlight(locked ? 0x68e0c9 : 0xf4b46e);
        parts.wheel.rotation.y += wheelDelta;
        parts.cover.material = failed ? highlight(0xff4d4d) : cover;
        for (const fly of [parts.left, parts.right]) {
          fly.material = failed ? highlight(0xff4d4d) : active ? highlight(0xff944d) : original;
          // Show actuator state at a visible speed, independent of frame rate.
          if (!failed && active) fly.rotation.x += 12 * dt;
        }
      }
    };
  }
  return {
    create, wheelRadius, face, pivotX, frontExtent: 175,
    dockHeight: dockZ - groundZ,
    deckHeight: deckZ - groundZ,
    topHeight: fastenerZ - groundZ
  };
})();
