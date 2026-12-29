/* W0 stays a single selectable purchasing item. Shade its two solids separately.
   CAD models the smooth crown. Sipes are a display treatment, never collision geometry. */
function wheelMaterial(geometry,part,profile,z0){
  const vertices=geometry.getAttribute('position'), normal=geometry.getAttribute('normal');
  const rgb=[], surface=[];
  const [ys,rs]=profile.shoulder_center_y_r_mm, join=profile.join_y_r_mm[0];
  const rim=profile.rim_radius_mm, half=profile.width_mm/2;
  const unit=new THREE.Vector3(), color=new THREE.Color();
  for(let i=0;i<vertices.count;i++){
    const x=vertices.getX(i),y=vertices.getY(i),z=vertices.getZ(i)-z0;
    const r=Math.hypot(x,z),a=Math.abs(y);
    const rubber=i<part.tireVertices, tread=r>rs-.003;
    if(rubber){
      if(tread){
        // The two tangent seams and the circumferential STEP seam share a normal.
        const yc=a<=join?0:Math.sign(y)*ys;
        const rc=a<=join?profile.crown_center_r_mm:rs;
        unit.set(x*(r-rc)/r,y-yc,z*(r-rc)/r).normalize();
        normal.setXYZ(i,unit.x,unit.y,unit.z);
      }
      const cavity=(!tread && r>rim+.15 && (Math.abs(normal.getY(i))<.9 || a<half-1));
      color.set(tread?0x353c44:0x31373e);
      if(cavity)color.set(0x1d242c).multiplyScalar(.045+.72*Math.pow(a/half,4));
    }else{
      const u=Math.abs(normal.getY(i));
      color.set(0xc5ccd1);
      if(r>=rim-3.02 && u<.8)color.multiplyScalar(.66);
      if(r<rim-2.95)color.multiplyScalar(.76);
    }
    rgb.push(color.r,color.g,color.b);
    surface.push(rubber?1:0);
  }
  geometry.setAttribute('color',new THREE.Float32BufferAttribute(rgb,3));
  geometry.setAttribute('rubber',new THREE.Float32BufferAttribute(surface,1));
  const material=new THREE.MeshStandardMaterial({vertexColors:true,roughness:.72,metalness:.07});
  const showTread={value:1};
  material.userData.showTread=showTread;
  material.onBeforeCompile=shader=>{
    shader.uniforms.showTread=showTread;
    shader.vertexShader='attribute float rubber; varying float isTire; varying vec3 treadP;\n'+shader.vertexShader
      .replace('#include <begin_vertex>','#include <begin_vertex>\n isTire=rubber; treadP=position-vec3(0.,0.,'+z0.toFixed(4)+');');
    shader.fragmentShader='varying float isTire; varying vec3 treadP; uniform float showTread;\n'+shader.fragmentShader
      .replace('#include <roughnessmap_fragment>','#include <roughnessmap_fragment>\n roughnessFactor=mix(.41,.76,isTire);')
      .replace('#include <metalnessmap_fragment>','#include <metalnessmap_fragment>\n metalnessFactor=mix(.33,.03,isTire);')
      .replace('#include <color_fragment>',`#include <color_fragment>
        float side=abs(treadP.y);
        float radial=length(treadP.xz);
        float phase=atan(treadP.x,treadP.z)*(36./6.28318530718);
        float s=phase+.5*step(0.,treadP.y);
        float offset=abs(fract(s)-.5)*2.;
        float track=abs(side-(4.6+3.2*offset));
        float slot=abs(fract(s+.013*(side-6.))-.5)*13.2;
        float dist=min(track,max(slot,5.3-side));
        float px=max(.08,min(.90,fwidth(dist)*.65));
        float groove=1.-smoothstep(.39-px,.45+px,dist);
        float edge=smoothstep(.4-px,.6+px,dist)*(1.-smoothstep(.7-px,.9+px,dist));
        float strength=isTire*showTread*smoothstep(${rs.toFixed(4)}+1.0,${rs.toFixed(4)}+3.8,radial);
        diffuseColor.rgb*=1.+strength*(-.77*groove+.16*edge);
        float bead=abs(radial-${(rim+.62).toFixed(4)});
        diffuseColor.rgb*=1.-isTire*.4*(1.-smoothstep(.13,.30,bead));
        float seatOcclusion=mix(.6,1.,smoothstep(0.,8.,abs(radial-29.)));
        float lipOcclusion=mix(.55,1.,smoothstep(0.,7.,abs(radial-${(rim-3).toFixed(4)})));
        float web=1.-smoothstep(2.,2.6,side);
        float rimLighting=mix(.77,1.,smoothstep(3.,${half.toFixed(4)},side));
        diffuseColor.rgb*=mix(mix(rimLighting,lipOcclusion*seatOcclusion,web),1.,isTire);
      `);
  };
  material.customProgramCacheKey=()=> 'crowned-tire-'+z0+'-'+rs;
  return material;
}
