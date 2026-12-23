// Water on the windscreen, seen from inside: a thin-film fluid solved on the glass every frame.
//  Each cell holds a depth of water (mm) and its velocity. Rain adds water where it lands. Gravity, the airflow and the car's own
//  g-forces push it, surface tension draws it into beads and rivulets, the glass holds thin water back until enough has gathered,
//  and volume is conserved as it moves. The blades scoop up whatever lies in their path, carry it as a wave and leave a thin wet smear.
import * as THREE from 'three';
import { U } from './scenery.js';
const SL = 1.15, clamp = (v, a, b) => v < a ? a : v > b ? b : v, R = Math.random, SPAN = 1.52, A0 = .09, SQ = .86;
const VS = 'varying vec2 g; void main(){ g=position.xy*.5+.5; gl_Position=vec4(position.xy,0.,1.); }';
const NOISE = 'float h1(vec2 p){p=fract(p*vec2(123.34,456.21));p+=dot(p,p+45.32);return fract(p.x*p.y);} float n1(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h1(i),h1(i+vec2(1,0)),f.x),mix(h1(i+vec2(0,1)),h1(i+vec2(1,1)),f.x),f.y);}\n';
export class RainGlass {
  constructor(r, Q) {
    this.r = r; this.W = Q.glass; this.sub = Q.film; this.t = 0; this.wa = 0; this.ph = 0; this.lo = this.hi = this.a0 = 0; this.F = [0, 5]; this.uTx = { value: new THREE.Vector2(1, 1) }; this.uD = { value: new THREE.Vector2(1, 1) };
    const rt = () => new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, format: THREE.RGBAFormat, depthBuffer: false, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter }); this.A = rt(); this.B = rt();
    const M = (fs, u) => new THREE.ShaderMaterial({ uniforms: { tS: { value: null }, uTx: this.uTx, uD: this.uD, ...u }, vertexShader: VS, fragmentShader: 'varying vec2 g; uniform sampler2D tS; uniform vec2 uTx,uD;\n' + fs, depthTest: false, depthWrite: false, blending: THREE.NoBlending });
    this.uW = { value: [new THREE.Vector4(), new THREE.Vector4()] }; this.cam = new THREE.OrthographicCamera(-1, 1, 1, -1, -1, 1); this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2)); this.quad.frustumCulled = false; this.qs = new THREE.Scene(); this.qs.add(this.quad);
    // polar position on a blade's arc: x distance from the pivot, y 0..1 along the stroke. The blades run flattened circles.
    const ARC = `uniform vec4 uW[2]; vec2 pol(vec2 p,vec4 w){ vec2 d=vec2(w.x-p.x,(w.y-p.y)/${SQ * SL}); return vec2(length(d),(atan(d.y,d.x)-${A0})/${SPAN}); } vec2 unp(vec2 q,vec4 w){ float a=q.y*${SPAN}+${A0}; return vec2(w.x-cos(a)*q.x,w.y-sin(a)*q.x*${SQ * SL}); }\n`;
    // ---- the blades
    this.mW = M(NOISE + ARC + `uniform vec4 uA; void main(){ vec4 s=texture2D(tS,g); vec2 p=g*uD; float dir=uA.z; if(dir!=0.) for(int i=0;i<2;i++){ vec4 w=uW[i]; vec2 q=pol(p,w); if(q.x<w.z*.17||q.x>w.z*1.10) continue; float edge=smoothstep(w.z*1.10,w.z*1.085,q.x)*smoothstep(w.z*.17,w.z*.185,q.x), fr=dir>0.?uA.y:uA.x, m=.014/(q.x*${SPAN}); float ah=(q.y-fr)*dir*q.x*${SPAN}; // metres in front of the rubber
        if(q.y>uA.x-m&&q.y<uA.y+m&&ah<=0.){ float st=n1(vec2(q.x*520.,uA.w))*.6+n1(vec2(q.x*1700.,uA.w+3.))*.4; float film=.010+.030*smoothstep(.66,.95,st); s=mix(s,vec4(min(s.r,film),0.,0.,1.),edge); }
        else if(ah>0.&&ah<.011){ float a0=dir>0.?uA.x-m:uA.y+m, sum=0.; for(int k=0;k<18;k++){ float t=(float(k)+.5)/18.; sum+=max(0.,texture2D(tS,unp(vec2(q.x*(1.-.0045*(1.-t)),mix(a0,fr,t)),w)/uD).r); } float area=sum/18.*abs(fr-a0)*q.x*${SPAN}; float pf=ah/.011, prof=2.*(1.-pf); vec2 tan=normalize(unp(vec2(q.x,q.y+.01*dir),w)-p); float add=area*.97/.011*prof*edge; s.r=min(s.r+add,3.2); s.gb=mix(s.gb,tan*.22,step(.02,add)*.6); s.a=1.; } }
        gl_FragColor=s; }`, { uW: this.uW, uA: { value: new THREE.Vector4() } });
    // ---- forces
    this.mV = M(NOISE + `uniform vec4 uF; uniform float uDt,uS; float H(vec2 o){ return texture2D(tS,g+o*uTx).r; }
      void main(){ vec4 s=texture2D(tS,g); float h=s.r; if(h<.0008){ gl_FragColor=vec4(h,0.,0.,s.a); return; } vec2 p=g*uD;
        // surface tension as attraction between nearby water, balanced by its own pressure when it piles up
        vec2 c=vec2(0.); float nb=0.; for(int i=0;i<8;i++){ float a=float(i)*.785398; vec2 d=vec2(cos(a),sin(a)); float q=min(H(d*2.3*uS),1.1), q2=min(H(d*4.8*uS),1.1); c+=d*(q*.55+q2*.45); nb+=q; } c/=8.; nb/=8.;
        float l=H(vec2(-1,0)),r=H(vec2(1,0)),b=H(vec2(0,-1)),t=H(vec2(0,1)); vec2 pr=-vec2(r*r-l*l,t*t-b*b);
        float fan=(g.x-.5)*2.; vec2 f=vec2(uF.x+fan*uF.z,uF.y); f*=.036*(.10+min(h,2.2)*1.15); vec2 v=s.gb+uDt*(f*60.+c*22.+pr*2.4);
        // drag against the glass: thin water creeps, deep water runs. Dirt and wax hold the edge of a bead still.
        float k=1.5+.55/(h*h+.035); v/=1.+uDt*k; float hold=(.55+1.15*n1(p*150.))*(.55+.9*n1(p*37.+9.))*mix(1.,.55,s.a*smoothstep(.15,.5,nb))*1.05/(.22+h*.8+nb*nb*3.2); float sp=length(v); v*=max(0.,sp-uDt*hold)/max(sp,1e-5);
        gl_FragColor=vec4(h,v,s.a); }`, { uF: { value: new THREE.Vector4() }, uDt: { value: 0 }, uS: { value: 1 } });
    // ---- movement: what leaves one cell arrives in the next
    this.mT = M(`uniform float uC,uDry; vec4 T(vec2 o){ return texture2D(tS,g+o*uTx); } vec2 V(vec4 s){ vec2 v=s.gb*uC; float m=abs(v.x)+abs(v.y); return m>.92?v*(.92/m):v; }
      void main(){ vec4 c=T(vec2(0)),l=T(vec2(-1,0)),r=T(vec2(1,0)),b=T(vec2(0,-1)),t=T(vec2(0,1)); vec2 v=V(c); float il=max(V(l).x,0.)*l.r, ir=max(-V(r).x,0.)*r.r, ib=max(V(b).y,0.)*b.r, it=max(-V(t).y,0.)*t.r, keep=c.r*(1.-abs(v.x)-abs(v.y)), h=keep+il+ir+ib+it; vec2 m=(c.gb*keep+l.gb*il+r.gb*ir+b.gb*ib+t.gb*it)/max(h,1e-5);
        vec2 e=min(g,1.-g)/uTx; h*=smoothstep(-.5,3.,min(e.x,e.y)); h=max(0.,h-uDry*(.004+.02*step(h,.03))); gl_FragColor=vec4(h,m,max(c.a-uDry*.16,clamp(h*9.,0.,1.))); }`, { uC: { value: 0 }, uDry: { value: 0 } });
    // ---- rain landing: adds water and a little outward kick that rings through whatever is already there
    const n = this.nd = 1600, gm = new THREE.InstancedBufferGeometry(); gm.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0], 3)); gm.setIndex([0, 1, 2, 0, 2, 3]); this.dA = new THREE.InstancedBufferAttribute(new Float32Array(n * 4), 4).setUsage(THREE.DynamicDrawUsage); gm.setAttribute('aO', this.dA); this.dg = gm; this.dn = 0;
    const dm = new THREE.Mesh(gm, new THREE.ShaderMaterial({ uniforms: { uD: this.uD }, vertexShader: 'attribute vec4 aO; uniform vec2 uD; varying vec2 q; varying float k; void main(){ q=position.xy; k=aO.w; gl_Position=vec4((aO.xy+q*aO.z)/uD*2.-1.,0.,1.); }', fragmentShader: 'varying vec2 q; varying float k; void main(){ float d=dot(q,q); if(d>1.) discard; float w=(1.-d); gl_FragColor=vec4(w*w*k,q*w*k*.16,w*.6); }', depthTest: false, depthWrite: false, transparent: true, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor })); dm.frustumCulled = false; this.ds = new THREE.Scene(); this.ds.add(dm);
    // ---- looking through it
    this.m = new THREE.ShaderMaterial({ side: THREE.DoubleSide, depthTest: false, depthWrite: false, transparent: true, uniforms: { tC: { value: null }, tB: { value: null }, tB2: { value: null }, tD: { value: null }, tS: { value: null }, uR: { value: 0 }, uPx: { value: new THREE.Vector2() }, uTx: this.uTx, uD: this.uD, uDust: { value: 0 }, uCr: { value: 0 }, uFogC: U.fogC, uSunC: U.sunC, uSunD: U.sunD, uGm: { value: new THREE.Vector4() } },
      vertexShader: 'varying vec3 r,wp; varying vec2 g; uniform vec4 uGm; void main(){ r=position; g=vec2((position.x-uGm.x)/(uGm.y-uGm.x),(position.z-uGm.z)/(uGm.w-uGm.z)); vec4 w=modelMatrix*vec4(position,1.); wp=w.xyz; gl_Position=projectionMatrix*viewMatrix*w; }',
      fragmentShader: `varying vec3 r,wp; varying vec2 g; uniform sampler2D tC,tB,tB2,tS; uniform highp sampler2D tD; uniform float uR,uDust,uCr; uniform vec2 uPx,uTx,uD; uniform vec3 uFogC,uSunC,uSunD;\n` + NOISE + `
      float cel(vec2 p){vec2 i=floor(p),f=fract(p);float a=9.,b=9.;for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){vec2 e=vec2(x,y);vec2 o=vec2(h1(i+e),h1(i+e+7.3));float d=length(e+o-f);if(d<a){b=a;a=d;}else if(d<b)b=d;}return b-a;}
      // smooth (B-spline) reading of the film, so the surface has no steps in it
      float film(vec2 p){ vec2 q=p/uTx-.5,i=floor(q),f=q-i; vec2 w0=(1.-f)*(1.-f)*(1.-f)/6.,w1=(4.-6.*f*f+3.*f*f*f)/6.,w3=f*f*f/6.,w2=1.-w0-w1-w3; vec2 s0=w0+w1,s1=w2+w3,a=(i-.5+w1/s0)*uTx,b=(i+1.5+w3/s1)*uTx; return s0.y*(s0.x*texture2D(tS,a).r+s1.x*texture2D(tS,vec2(b.x,a.y)).r)+s1.y*(s0.x*texture2D(tS,vec2(a.x,b.y)).r+s1.x*texture2D(tS,b).r); }
      void main(){ vec2 u=gl_FragCoord.xy*uPx; vec2 jx=dFdx(g*uD), jy=dFdy(g*uD); if(gl_FragCoord.z>textureLod(tD,u,0.).x+.00002) discard; vec2 p=vec2(r.x,r.z*1.35); vec3 col=texture2D(tC,u).rgb; vec3 V=normalize(wp-cameraPosition); float sun=pow(max(dot(V,uSunD),0.),6.);
        if(uR>0.){ vec2 e=max(uTx*1.1,(abs(dFdx(g))+abs(dFdy(g)))*.85); float h=film(g), hx=film(g+vec2(e.x,0.))-film(g-vec2(e.x,0.)), hy=film(g+vec2(0.,e.y))-film(g-vec2(0.,e.y)); vec2 gr=vec2(hx,hy)*.001/(2.*e*uD); // slope of the surface, mm per mm
          vec2 sv=vec2(dot(gr,jx),dot(gr,jy))/max(length(jx),1e-7); float sl=length(sv); sv*=1./sqrt(1.+.55*sl*sl); // the light bends by a third of the slope: gentle ripples in a film, a whole upside-down view in a bead
          float wetk=smoothstep(.004,.05,h); vec2 off=sv*.42*vec2(uPx.x/uPx.y,1.); vec2 q=clamp(u+off,.004,.996); float bl=smoothstep(.10,.60,sl); vec3 rf=mix(texture2D(tC,q).rgb,texture2D(tB,q).rgb,.10+.65*bl); rf=mix(rf,texture2D(tB2,q).rgb,bl*.35);
          vec3 nn=normalize(vec3(-sv*1.25,1.)); float rim=smoothstep(.45,1.5,sl); rf*=1.-.50*rim*(.72-.28*nn.y); rf+=uFogC*.34*smoothstep(.05,.7,nn.y)*bl; float gl=pow(max(dot(nn,normalize(vec3(-.28,.52,.80))),0.),60.)*smoothstep(.05,.25,h)*smoothstep(.08,.3,sl); rf+=(uFogC*.9+uSunC*.12)*gl*.8;
          col=mix(col,rf,wetk); col=mix(col,texture2D(tB,u).rgb,(1.-wetk)*.10); }
        float dn=n1(p*14.)*.5+n1(p*60.)*.5; float du=uDust*(1.-uR)*(.35+.9*dn); col=mix(col,uFogC*vec3(.62,.54,.42),du*.16); col+=uSunC*vec3(1.,.86,.66)*sun*du*.10; col*=.965;
        if(uCr>.5){ float ck=smoothstep(.035,.0,cel(p*8.))+smoothstep(.05,.0,cel(p*23.))*.4; ck=clamp(ck,0.,1.); vec3 rr=texture2D(tC,u+vec2(h1(floor(p*8.))-.5,h1(floor(p*8.)+3.)-.5)*.012).rgb; col=mix(rr,uFogC*1.15,ck*.75); }
        gl_FragColor=vec4(col,1.); }` });
    this.mesh = null; this.gs = new THREE.Scene();
  }
  attach(view) {
    if (this.view === view) return; this.view = view; if (this.mesh) this.gs.remove(this.mesh); this.mesh = new THREE.Mesh(view.A.geo.wind, this.m); this.mesh.frustumCulled = false; this.mesh.matrixAutoUpdate = false; this.gs.add(this.mesh); const m = view.A.glass; this.m.uniforms.uGm.value.set(m.x0, m.x1, m.z0, m.z1);
    this.w = m.x1 - m.x0; this.h = (m.z1 - m.z0) * SL; this.uD.value.set(this.w, this.h); const W = this.W, H = Math.round(W * this.h / this.w); this.A.setSize(W, H); this.B.setSize(W, H); this.uTx.value.set(1 / W, 1 / H); this.cell = this.w / W; this.mV.uniforms.uS.value = .00105 / this.cell; view.wip.forEach((w, i) => this.uW.value[i].set(w.x - m.x0, (w.z - m.z0) * SL, w.L, 0)); this.reset();
  }
  reset() { this.first = true; this.warm = 1; }
  // blades: smooth back and forth
  wipers(dt, rain) { const v = this.view, per = 1.2; const a0 = this.a0 = this.wa; if (rain || this.ph > .001) { this.ph += dt / per; if (this.ph >= 1) { this.ph = rain ? this.ph - 1 : 0; this.stroke = (this.stroke || 0) + 1; } } this.wa = .5 - .5 * Math.cos(this.ph * 6.28318); v.wa = this.wa; if (Math.abs(a0 - this.wa) > 1e-5) v.poseWipers(); }
  pass(m, extra) { m.uniforms.tS.value = this.A.texture; this.quad.material = m; this.r.setRenderTarget(this.B); this.r.render(this.qs, this.cam);[this.A, this.B] = [this.B, this.A]; }
  rainOn(n, sp) { const a = this.dA.array; n = Math.min(n, this.nd); for (let i = 0; i < n; i++) { const u = R(), big = R() < .12 ? .0016 : 0, r = .0013 + u * u * .0026 + big; a[i * 4] = R() * this.w; a[i * 4 + 1] = R() * this.h; a[i * 4 + 2] = r * 1.25; a[i * 4 + 3] = .50 + r * 210; } this.dn = n; }
  update(dt, car, rain, inside) {
    this.t += dt; this.wipers(dt, rain > 0); if (!inside || dt <= 0) return; const r = this.r, old = r.autoClear, cc = r.getClearColor(new THREE.Color()), ca = r.getClearAlpha(); r.setClearColor(0, 0); r.autoClear = false; if (this.first || rain <= 0) { for (const t of [this.A, this.B]) { r.setRenderTarget(t); r.clear(); } this.first = false; }
    if (rain > 0) {
      const sp = Math.max(0, car.frame.speed), lat = clamp(car.latG || 0, -1.2, 1.2), lon = clamp(car.lonG || 0, -1.2, 1.2), k = 1 - Math.exp(-dt * 7), F = this.F, air = Math.min(24, sp * sp * .019); F[0] += (lat * 7 - F[0]) * k; F[1] += (4.9 - air + lon * -2.2 - F[1]) * k; const step = Math.min(dt, .034);
      if (this.wa !== this.a0) { this.mW.uniforms.uA.value.set(Math.min(this.a0, this.wa), Math.max(this.a0, this.wa), this.wa > this.a0 ? 1 : -1, (this.stroke || 0) % 64 * 7.3 + (this.wa > this.a0 ? 0 : 3.7)); this.pass(this.mW); }
      const N = (5200 + 170 * Math.min(sp, 34)) * rain * step + (this.warm ? 1200 : 0); this.warm = 0; this.rainOn(Math.floor(N) + (R() < N % 1 ? 1 : 0), sp); this.dA.needsUpdate = true; this.dg.instanceCount = this.dn; r.setRenderTarget(this.A); r.render(this.ds, this.cam);
      const K = this.sub, sd = step / K, v = this.mV.uniforms, t = this.mT.uniforms; v.uF.value.set(F[0], F[1], Math.min(9, air * .45), Math.min(1, sp / 30)); v.uDt.value = sd * 7; t.uC.value = sd / this.cell * .55; t.uDry.value = sd; for (let i = 0; i < K; i++) { this.pass(this.mV); this.pass(this.mT); }
    }
    r.setRenderTarget(null); r.autoClear = old; r.setClearColor(cc, ca);
  }
  draw(cam, rain, dust, sp, dst, sharp, blur, blur2, depth, gfx) { const u = this.m.uniforms, v = this.view, cr = v.un.uPane.value[7]; if (cr > 1.5) return; u.tS.value = this.A.texture; u.tC.value = sharp; u.tB.value = blur; u.tB2.value = blur2; u.tD.value = depth; u.uR.value = rain; u.uDust.value = dust; u.uCr.value = cr; u.uPx.value.set(1 / gfx.w, 1 / gfx.h); this.mesh.matrix.copy(v.g.matrix); this.mesh.matrixWorldNeedsUpdate = true; const r = this.r, a = r.autoClear; r.autoClear = false; r.setRenderTarget(dst); r.render(this.gs, cam); r.autoClear = a; }
}
