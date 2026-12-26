// Benchmark of the live estimate (v0.42) and the simple magnetic circuit against the tool's own finer finite-element solvers.
// Usage: node benchmark_v42.js AM_Motor_Studio_v42.html out.json    (needs playwright; CHROME=path to a Chrome binary)
// Compared quantity: torque from the no-load phase flux linkage at the drawn rotor position, at 2 A RMS line current.
// Radial: 2D FEM, mesh level 2. Axial: 3D scalar-potential FEM, mesh level 2 (coil flux averaged over tooth height).
const path=require('path'),fs=require('fs');let pw;try{pw=require('playwright')}catch{pw=require(process.env.PLAYWRIGHT||'/opt/npm-tools/node_modules/playwright')}
(async()=>{const b=await pw.chromium.launch({executablePath:process.env.CHROME||undefined,args:['--no-sandbox']});const p=await b.newPage();
await p.goto('file://'+path.resolve(process.argv[2]));await p.waitForTimeout(1500);
const cases=[];for(const topology of ['outer','inner','axial']){
 for(const [teeth,poles] of [[6,4],[6,8],[9,6],[9,8],[9,10],[9,12],[12,8],[12,10],[12,14],[12,16],[15,10],[15,14],[15,16],[18,12],[18,14],[18,16],[18,20],[24,20],[24,22]])cases.push(['slot/pole',{topology,teeth,poles,turns:4}]);
 for(const gap of [.3,.6,.9,1.2,1.5,2])cases.push(['gap',{topology,gap,bearingSpacing:topology==='axial'?44:34}]);
 for(const mu of [2,5,6.5,8,10,20,50])cases.push(['mu',{topology,mu}]);
 for(const tooth of [30,40,48,60])cases.push(['tooth',{topology,tooth,turns:4}]);
 for(const magnet of [1.5,3,5])cases.push(['magnet',{topology,magnet,bearingSpacing:topology==='axial'?44:34}]);}
const rows=[];for(const [set,ch] of cases){const r=await p.evaluate(([set,ch])=>{
 const old=s;s={...defaults,...(ch.topology==='axial'?{bearingSpacing:41}:{}),...ch};try{const err=evaluateDesign(s);if(err)return {set,...ch,skipped:err};
 const cs=coilSpec(),co=windingLayout().coils,k=1.5*s.poles/2*s.turns*Math.SQRT2*phaseCurrent(),t0=performance.now(),l=liveField42(s,cs,windingLayout()),ms=performance.now()-t0;let L=[0,0,0],nodes,rel;
 const amp=()=>Math.hypot(2/3*(L[0]-.5*L[1]-.5*L[2]),(L[1]-L[2])/Math.sqrt(3));
 if(s.topology!=='axial'){const FS=eval('('+fieldSolve.toString().replace('solution:q.bh?sol:null','solution:sol,sideNodes,sideAreas')+')'),d=FS({...s,current:1e-9,fieldMode:'loaded',fieldAngle:0,fieldCoils:co,fieldCoilSpec:cs},2);nodes=d.nodes;rel=d.rel;
  co.forEach((c,i)=>{if(!c)return;const m=[0,1].map(z=>{let v=0;for(const [n,w] of d.sideNodes[2*i+z])v+=w*d.solution[n];return v/d.sideAreas[2*i+z]});L[c.phase]+=c.sign*s.stack*1e-3*(m[1]-m[0])})}
 else{const AS=eval('('+axialFieldSolve.toString().replace('return {axial3D:true,','return {sol,material,axial3D:true,')+')'),d=AS({...s,fieldCoilSpec:cs},2),{x,y,z,nx,ny,sol,material}=d,S=nx*ny,flux=new Float64Array(s.teeth),ks=[];nodes=d.nodes;rel=d.rel;
  for(let q=0;q<z.length-1;q++){const m=(z[q]+z[q+1])*500;if(m>s.yoke+.3&&m<s.yoke+s.stack-.3)ks.push(q)}let H=0;for(const q of ks)H+=z[q+1]-z[q];const half=(cs.innerHalf+cs.outerHalf)/2,a=cs.r0-cs.ins-cs.pack/2,bb=cs.r1+cs.ins+cs.pack/2;
  for(const q of ks)for(let j=0;j<ny-1;j++)for(let i=0;i<nx-1;i++)for(let u=0;u<3;u++)for(let v=0;v<3;v++){const X=x[i]+(x[i+1]-x[i])*(u+.5)/3,Y=y[j]+(y[j+1]-y[j])*(v+.5)/3,R=Math.hypot(X,Y)*1e3;if(R<a||R>bb)continue;const th=Math.atan2(Y,X)/(2*Math.PI)*s.teeth,t=Math.round(th);if(Math.abs(th-t)/s.teeth*2*Math.PI>half)continue;const n=i+j*nx+q*S,dz=z[q+1]-z[q],g=((sol[n+S]-sol[n])+(sol[n+1+S]-sol[n+1])+(sol[n+nx+S]-sol[n+nx])+(sol[n+nx+1+S]-sol[n+nx+1]))/4/dz,mu=material(X,Y,(z[q]+z[q+1])/2)[0];flux[(t+s.teeth)%s.teeth]-=mu*g*(x[i+1]-x[i])*(y[j+1]-y[j])/9*dz/H}
  co.forEach((c,i)=>{if(c)L[c.phase]+=c.sign*flux[i]})}
 const a=analysis(s.mu);return {set,topology:s.topology,teeth:s.teeth,poles:s.poles,gap:s.gap,mu:s.mu,tooth:s.tooth,magnet:s.magnet,turns:s.turns,circuit:circuitAnalysis42(s.mu).T,live:k*l.lambda0,average:a.T,fem:k*amp(),ms,nodes,rel}}finally{s=old}},[set,ch]);rows.push(r)}
// Values quoted in the learning tasks (average ideal torque, copper loss, voltage)
const tasks=await p.evaluate(()=>{const old=s,o={};const g=(n,ch)=>{s={...defaults,...ch};const e=evaluateDesign(s),a=analysis(s.mu);o[n]={err:e,T:a.T,E:a.E,Pcu:a.Pcu,Vmin:a.Vmin,B1:a.B1,kw:a.kw,circuit:a.circuitT}};
 g('outer',{});g('inner',{topology:'inner'});g('axial',{topology:'axial',bearingSpacing:41});g('gap1.2',{gap:1.2});g('mu10',{mu:10});g('mu1000',{mu:1000});g('turns30',{turns:30});g('alternate',{windingType:'alternate'});g('6/20',{teeth:6,poles:20});g('12/10',{poles:10});g('9/8',{teeth:9,poles:8});g('delta',{connection:'delta'});s=old;return o});
fs.writeFileSync(process.argv[3],JSON.stringify({rows,tasks},null,1));await b.close()})();
