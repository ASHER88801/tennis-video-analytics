// ---- 坐标：x 向右，y 向上，z 指向镜头一侧（近端为正），单位米，原点在网中点
const G=9.81,DRAG=.0196,HW=4.115,DW=5.485,HL=11.885,SL=6.4;
const PRE={full:[[-DW,HL],[DW,HL],[DW,-HL],[-DW,-HL]],single:[[-HW,HL],[HW,HL],[HW,-HL],[-HW,-HL]],service:[[-HW,SL],[HW,SL],[DW,-HL],[-DW,-HL]],net:[[-DW,0],[DW,0],[DW,-HL],[-DW,-HL]]};
function solve(A,b){const n=b.length;A=A.map((r,i)=>[...r,b[i]]);for(let i=0;i<n;i++){let m=i;for(let r=i;r<n;r++)if(Math.abs(A[r][i])>Math.abs(A[m][i]))m=r;if(Math.abs(A[m][i])<1e-12)return null;[A[i],A[m]]=[A[m],A[i]];for(let r=0;r<n;r++)if(r!=i){const f=A[r][i]/A[i][i];for(let c=i;c<=n;c++)A[r][c]-=f*A[i][c]}}return A.map((r,i)=>r[n]/r[i])}
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],norm=a=>Math.hypot(...a),mul=(a,k)=>a.map(v=>v*k),add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]);
// 四个地面点 -> 相机（焦距、姿态、位置）
function camera(world,img,W,H){const A=[],b=[];world.slice(0,4).forEach(([X,Z],i)=>{const u=img[i][0]-W/2,v=img[i][1]-H/2;A.push([X,Z,1,0,0,0,-u*X,-u*Z],[0,0,0,X,Z,1,-v*X,-v*Z]);b.push(u,v)});const h=solve(A,b);if(!h)return null;
 const h1=[h[0],h[3],h[6]],h2=[h[1],h[4],h[7]],h3=[h[2],h[5],1];let best=null;
 for(let i=0;i<=400;i++){const f=W*.35*Math.pow(14,i/400),a=[h1[0]/f,h1[1]/f,h1[2]],c=[h2[0]/f,h2[1]/f,h2[2]],na=norm(a),nc=norm(c),e=(dot(a,c)/na/nc)**2+((na-nc)/(na+nc))**2*4;if(!best||e<best.e)best={e,f}}
 const f=best.f;let a=[h1[0]/f,h1[1]/f,h1[2]],c=[h2[0]/f,h2[1]/f,h2[2]],t=[h3[0]/f,h3[1]/f,h3[2]];let s=2/(norm(a)+norm(c));if(t[2]<0)s=-s;a=mul(a,s);c=mul(c,s);t=mul(t,s);
 // 正交化
 a=mul(a,1/norm(a));c=sub(c,mul(a,dot(a,c)));c=mul(c,1/norm(c));let y=cross(c,a);                 // 世界 y = z × x
 const R=[a,y,c],C=[-dot(a,t),-dot(y,t),-dot(c,t)];                                                  // 列向量，相机坐标 = R*world+t
 return refine({f,R,t,C,W,H,err:Math.sqrt(best.e)},world,img)}
function rot(w){const t=norm(w);if(t<1e-9)return [[1,0,0],[0,1,0],[0,0,1]];const k=mul(w,1/t),c=Math.cos(t),s=Math.sin(t),C=1-c;return [[c+k[0]*k[0]*C,k[0]*k[1]*C-k[2]*s,k[0]*k[2]*C+k[1]*s],[k[1]*k[0]*C+k[2]*s,c+k[1]*k[1]*C,k[1]*k[2]*C-k[0]*s],[k[2]*k[0]*C-k[1]*s,k[2]*k[1]*C+k[0]*s,c+k[2]*k[2]*C]]}
const apply=(M,v)=>M.map(r=>dot(r,v));
function refine(cam,world,img){const mk=p=>{const Q=rot(p.slice(0,3)),R=cam.R.map(c=>apply(Q,c)),t=add(cam.t,p.slice(3,6)),f=cam.f*Math.exp(p[6]);return {...cam,f,R,t,C:R.map(c=>-dot(c,t))}},res=p=>{const c=mk(p),r=[];world.forEach(([x,z],i)=>{const q=proj(c,[x,0,z])||[1e4,1e4];r.push(q[0]-img[i][0],q[1]-img[i][1])});r.push(p[6]*.5);return r};
 let p=[0,0,0,0,0,0,0],lam=1e-3,r=res(p),e=r.reduce((s,v)=>s+v*v,0);for(let it=0;it<40;it++){const J=p.map((_,k)=>{const d=k<3||k==6?1e-5:1e-4,q=[...p];q[k]+=d;return res(q).map((v,i)=>(v-r[i])/d)}),A=J.map((a,i)=>J.map((b,j)=>a.reduce((s,v,k)=>s+v*b[k],0)*(i==j?1+lam:1)+(i==j?1e-9:0))),g=J.map(a=>-a.reduce((s,v,k)=>s+v*r[k],0)),d=solve(A,g);if(!d)break;const q=p.map((v,i)=>v+d[i]),r2=res(q),e2=r2.reduce((s,v)=>s+v*v,0);if(e2<e){p=q;r=r2;if(e-e2<1e-9)break;e=e2;lam/=4}else lam*=6}
 const c=mk(p);c.rms=Math.sqrt(e/world.length);return c}
function proj(c,p){const q=add(add(add(mul(c.R[0],p[0]),mul(c.R[1],p[1])),mul(c.R[2],p[2])),c.t);if(q[2]<.05)return null;return [c.f*q[0]/q[2]+c.W/2,c.f*q[1]/q[2]+c.H/2,q[2]]}
// 像素 -> 高度为 h 的水平面
function lift(c,px,h){const d=[(px[0]-c.W/2)/c.f,(px[1]-c.H/2)/c.f,1],w=[dot(c.R[0],d),dot(c.R[1],d),dot(c.R[2],d)],k=(h-c.C[1])/w[1];if(!(k>0)||!isFinite(k))return null;return [c.C[0]+w[0]*k,h,c.C[2]+w[2]*k]}
// l 是升力系数：负数上旋（下坠更快），正数下旋
function fly(p,v,T,n=30,l=0){const o=[[0,p[0],p[1],p[2]]],dt=T/n,h=dt/2;let [x,y,z]=p,[a,b,c]=v;const ax=(a,b,c)=>{const s=Math.sqrt(a*a+b*b+c*c),q=Math.sqrt(a*a+c*c)+1e-9,k=l*s;return [-DRAG*s*a-k*b*a/q,-DRAG*s*b-G+k*q,-DRAG*s*c-k*b*c/q]};for(let i=1;i<=n;i++){const A=ax(a,b,c),ma=a+A[0]*h,mb=b+A[1]*h,mc=c+A[2]*h,B=ax(ma,mb,mc);x+=ma*dt;y+=mb*dt;z+=mc*dt;a+=B[0]*dt;b+=B[1]*dt;c+=B[2]*dt;o.push([i*dt,x,y,z])}return o}
function aim(a,b,T,l=0){let vx=(b[0]-a[0])/T,vy=(b[1]-a[1])/T+G*T/2,vz=(b[2]-a[2])/T,o,e;for(let k=0;k<7;k++){o=fly(a,[vx,vy,vz],T,30,l);e=o[30];const dx=b[0]-e[1],dy=b[1]-e[2],dz=b[2]-e[3];if(Math.abs(dx)+Math.abs(dy)+Math.abs(dz)<1e-6)break;vx+=dx/T;vy+=dy/T;vz+=dz/T}return {v:[vx,vy,vz],o}}
const at=(o,t)=>{const T=o[o.length-1][0],n=o.length-1,k=Math.max(0,Math.min(n-1e-6,t/T*n)),i=k|0,f=k-i;return [1,2,3].map(j=>o[i][j]+(o[i+1][j]-o[i][j])*f)};
// 一拍：击球像素/时间 + 落地像素/时间 -> 三维轨迹。h 为 null 时用中途的球位置反推击球高度
function shot(cam,hit,bounce,h,track,l=0){const T=bounce.t-hit.t;if(!(T>.08&&T<3))return null;const B=lift(cam,bounce.p,.033);if(!B)return null;
 const mid=(track||[]).filter(q=>q.t>hit.t+.02&&q.t<bounce.t-.02);
 const run=h=>{const A=lift(cam,hit.p,h);if(!A||Math.abs(A[2])>22||Math.abs(A[0])>14)return null;const r=aim(A,B,T,l);let e=0;for(const q of mid){const s=proj(cam,at(r.o,q.t-hit.t));if(!s)return null;e+=Math.min(400,(s[0]-q.p[0])**2+(s[1]-q.p[1])**2)}return {A,B,T,h,...r,rms:mid.length?Math.sqrt(e/mid.length):null,n:mid.length}};
 let best=null;if(h==null&&mid.length>=5){for(let k=.2;k<=3.2;k+=.1){const r=run(k);if(r&&(!best||r.rms<best.rms))best=r}if(best)for(let k=best.h-.08;k<=best.h+.081;k+=.02){const r=k>.05&&run(k);if(r&&r.rms<best.rms)best=r}if(best)best.fit=true}
 if(!best)best=run(h??1);if(!best)return null;const s=best;s.kmh=norm(s.v)*3.6;s.far=s.A[2]<0;s.T=T;
 // 过网高度
 for(let i=1;i<s.o.length;i++){const a=s.o[i-1],b=s.o[i];if(a[3]*b[3]<=0&&a[3]!=b[3]){const k=a[3]/(a[3]-b[3]);s.net=a[2]+(b[2]-a[2])*k;s.nx=a[1]+(b[1]-a[1])*k;break}}
 return s}
// ---- 找球：前后帧差分 + 小团块
function gray(d,W,H,soft){const n=W*H,g=new Uint16Array(n),a=new Uint16Array(n),o=new Uint8Array(n);for(let i=0,j=0;i<n;i++,j+=4)g[i]=(d[j]*77+d[j+1]*150+d[j+2]*29)>>8;if(!soft){for(let i=0;i<n;i++)o[i]=g[i];return o}for(let y=0;y<H;y++)for(let x=1,i=y*W+1;x<W-1;x++,i++)a[i]=g[i-1]+2*g[i]+g[i+1];for(let y=1;y<H-1;y++)for(let x=1,i=y*W+1;x<W-1;x++,i++)o[i]=(a[i-W]+2*a[i]+a[i+W])>>4;return o}
function noise(p,c){const h=new Uint32Array(256);let n=0;for(let i=7;i<c.length;i+=37){h[Math.abs(p[i]-c[i])]++;n++}let s=0,k=0;while(s<n*.75)s+=h[k++];return k-1}
function blobs(p,c,n,rgb,W,H,th){th=th||(q=>q<=2?14:Math.max(9,Math.min(26,4+q*3.1)))(noise(p,c));const m=new Uint8Array(W*H),out=[],st=[],S=W/1280,mx=44*S,big=620*S*S;for(let y=1;y<H-1;y++)for(let x=1,i=y*W+1;x<W-1;x++,i++){const a=c[i]-p[i],b=c[i]-n[i];if((a>th&&b>th)||(a<-th&&b<-th))m[i]=1}
 for(let i=0;i<m.length;i++)if(m[i]==1){let k=0,sx=0,sy=0,sw=0,x0=W,x1=0,y0=H,y1=0,yel=0;st.length=0;st.push(i);m[i]=2;while(st.length){const q=st.pop(),x=q%W,y=q/W|0,w=Math.min(Math.abs(c[q]-p[q]),Math.abs(c[q]-n[q]));k++;sx+=x*w;sy+=y*w;sw+=w;yel+=(rgb[q*4]+rgb[q*4+1])/2-rgb[q*4+2];if(x<x0)x0=x;if(x>x1)x1=x;if(y<y0)y0=y;if(y>y1)y1=y;for(const e of [q-1,q+1,q-W,q+W,q-W-1,q-W+1,q+W-1,q+W+1])if(m[e]==1){m[e]=2;st.push(e)}}
  const w=x1-x0+1,h=y1-y0+1;if(k<2||k>big||w>mx||h>mx)continue;const cy=yel/k;out.push({p:[sx/sw+.5,sy/sw+.5],k,s:Math.min(2.2,sw/k/Math.max(28,th*1.9))+Math.max(-1,Math.min(1.5,cy/60))+Math.min(1,k/(w*h))*.6})}
 return out.sort((a,b)=>b.s-a.s).slice(0,42)}
// 弱信号找球：画质差时单个像素看不出来，就按球的大小把一小片合起来看，再除以当地的噪点水平。亮度和色差一起算
function planes(d,W,H){const n=W*H,Y=new Int32Array(n),U=new Int32Array(n),o=new Float32Array(n),q=new Float32Array(n);
 // 横向：亮度三点和，色差五点和
 for(let y=0,i=0,j=0;y<H;y++){let a=0,b=0,u0=0,u1=0,u2=0,u3=0;for(let x=0;x<W;x++,i++,j+=4){const r=d[j],g=d[j+1],c=d[j+2],l=r*77+g*151+c*28,u=r+g-2*c;if(x>0)Y[i-1]=a+b+l;if(x>1)U[i-2]=u0+u1+u2+u3+u;a=b;b=l;u0=u1;u1=u2;u2=u3;u3=u}Y[i-1]=a+b;U[i-1]=u1+u2+u3;U[i-2]=u0+u1+u2+u3}
 const k1=1/(256*9),k2=1/50;for(let y=0;y<H;y++){const i=y*W,a=y>0?i-W:-1,b=y<H-1?i+W:-1,c=y>1?i-2*W:-1,e=y<H-2?i+2*W:-1;if(c>=0&&e>=0)for(let x=0;x<W;x++){o[i+x]=(Y[a+x]+Y[i+x]+Y[b+x])*k1;q[i+x]=(U[c+x]+U[a+x]+U[i+x]+U[b+x]+U[e+x])*k2}else for(let x=0;x<W;x++){o[i+x]=((a>=0?Y[a+x]:0)+Y[i+x]+(b>=0?Y[b+x]:0))*k1;q[i+x]=((c>=0?U[c+x]:0)+(a>=0?U[a+x]:0)+U[i+x]+(b>=0?U[b+x]:0)+(e>=0?U[e+x]:0))*k2}}return [o,q]}
function peaks(P,C,N,W,H,K=26,th=5){const n=W*H,Z=new Float32Array(n),B=24,bw=Math.ceil(W/B),bh=Math.ceil(H/B),S=W/1280;
 for(let c=0;c<2;c++){const p=P[c],q=C[c],e=N[c],G=new Float32Array(bw*bh);for(let y=0;y<bh;y++)for(let x=0;x<bw;x++){let s=0,k=0;for(let v=y*B;v<Math.min(H,(y+1)*B);v+=2)for(let u=x*B;u<Math.min(W,(x+1)*B);u+=2){const i=v*W+u;s+=Math.abs(q[i]-p[i]);k++}G[y*bw+x]=s/k}
  const G2=G.map((_,i)=>{const x=i%bw,y=i/bw|0,L=[];for(let a=-1;a<2;a++)for(let b=-1;b<2;b++)if(x+a>=0&&x+a<bw&&y+b>=0&&y+b<bh)L.push(G[(y+b)*bw+x+a]);L.sort((a,b)=>a-b);return 1/(Math.max(.6,L[L.length>>1])*1.1+.35)});
  for(let y=0,i=0;y<H;y++){const g=(y/B|0)*bw;for(let x=0;x<W;x++,i++){const a=q[i]-p[i],b=q[i]-e[i];if(a*b<=0)continue;const z=(a>0?Math.min(a,b):-Math.max(a,b))*G2[g+(x/B|0)];Z[i]+=c?z*z*(a>0?.8:.24):z*z}}}
 const out=[],R=5*S,T=th*th;for(let y=4;y<H-4;y++)for(let x=4,i=y*W+4;x<W-4;x++,i++){const z=Z[i];if(z<T||z<Z[i-1]||z<Z[i+1]||z<Z[i-W]||z<Z[i+W]||z<Z[i-W-1]||z<Z[i+W+1]||z<Z[i-W+1]||z<Z[i+W-1])continue;out.push([z,x,y])}
 out.sort((a,b)=>b[0]-a[0]);const r=[];for(const o of out){if(r.some(q=>Math.abs(q.o[0]-o[1])<=R&&Math.abs(q.o[1]-o[2])<=R))continue;let s=0,sx=0,sy=0;for(let v=-4;v<=4;v++)for(let u=-4;u<=4;u++){const w=Math.max(0,Z[(o[2]+v)*W+o[1]+u]-o[0]*.25);s+=w;sx+=w*u;sy+=w*v}r.push({o:[o[1],o[2]],p:[o[1]+sx/s+.5,o[2]+sy/s+.5],z:Math.sqrt(o[0])});if(r.length>=K)break}return r}
// 两种找球结果合并：都看见的加分，只有弱信号看见的也收下
function join(b,k,W){const S=W/1280,o=b.map(e=>({...e}));for(const q of k){let m=null,d=6*S;for(const e of o){const v=Math.hypot(e.p[0]-q.p[0],e.p[1]-q.p[1]);if(v<d){d=v;m=e}}if(m){if(!m.z){m.z=q.z;m.s+=.25}}else o.push({p:q.p,k:6,z:q.z,s:.35+Math.min(1.5,q.z/14)})}return o.sort((a,b)=>b.s-a.s).slice(0,52)}
// ==== 读帧，出两套候选点。push(rgba, 时间) 逐帧喂，done() 收尾
// 转播片源常把 25/50 帧硬凑成 30/60 帧，每隔几帧有一张重复。只有重复得有规律时才去重，画面静止不算
function scanner(W,H,mode='all'){const pl=f=>f.pl??=planes(f.d,W,H),weak=(a,b,c,r)=>mode=='off'||mode=='auto'&&!soft?r:join(r,peaks(pl(a),pl(b),pl(c),W,H),W);let soft=null,k=0;const mv=[],dups=[],A=[],B=[];const move=(p,q)=>{let n=0,k=0;for(let i=1;i<p.length;i+=3*4*7+4){k++;if(Math.abs(p[i]-q[i])>7)n++}return n/k},cand=(a,b,c)=>({t:b.t,f:b.g?weak(a,b,c,blobs(a.g,b.g,c.g,b.d,W,H)):[],y:yblobs(a.d,b.d,c.d,W,H)});let N=[],U=[];const o={F1:[],F2:[],dup:0};
 o.push=(d,t)=>{const c={d,t,i:k++};if(N.length){const l=N[N.length-1];if(soft==null){soft=noise(gray(l.d,W,H),gray(d,W,H))>2;l.g=gray(l.d,W,H,soft)}}if(soft!=null)c.g=gray(d,W,H,soft);
  let dup=false;if(N.length){const m=move(N[N.length-1].d,d),s=mv.slice(-31).sort((x,y)=>x-y),md=s.length?s[s.length>>1]:0;dup=m<=md*.12&&(md>0||m==0)&&(s.length>4||m==0);if(!dup)mv.push(m)}dups.push(dup);
  N.push(c);if(N.length>3)N.shift();let last=null;if(N.length==3){last=cand(...N);A.push(last)}
  if(!dup){U.push(c);if(U.length>3)U.shift();if(U.length==3)B.push(last&&U[0]===N[0]&&U[1]===N[1]?{...last}:cand(...U))}};
 o.done=()=>{const T=A.length>1?(A[A.length-1].t-A[0].t)/(A.length-1):1/30,w=Math.max(8,Math.round(.7/T));let on=0,al=0;for(let i=0;i+w<=dups.length;i+=w){al++;const n=dups.slice(i,i+w).filter(Boolean).length;if(n>=Math.max(1,w*.06)&&n<=w*.62)on++}const reg=al>=2&&on/al>.8,F=reg?B:A,n=F.length;o.dup=reg?dups.filter(Boolean).length/dups.length:0;
  if(reg&&n>21){const t=F.map(f=>f.t),R=10;for(let i=0;i<n;i++){const lo=Math.max(0,Math.min(i-R,n-2*R-1)),hi=Math.min(n-1,lo+2*R);let sx=0,sy=0,xx=0,xy=0,q=hi-lo+1;for(let j=lo;j<=hi;j++){sx+=j;sy+=t[j];xx+=j*j;xy+=j*t[j]}const m=(q*xy-sx*sy)/(q*xx-sx*sx);F[i].t=(sy-m*sx)/q+m*i}}
  o.F1=F.map(f=>({t:f.t,c:f.f}));o.F2=F.map(f=>({t:f.t,c:f.y}));return n>1?(F[n-1].t-F[0].t)/(n-1):T};return o}
// 清理候选：不在球场上空的不要；老在同一处动的（计分牌、观众）和挤成一堆的（球员身体）降分
function tidy(cam,fr){const W=cam.W,S=W/1280,air=p=>{if(cam.C[1]>3){for(const y of [0,1,2,3.5,5,7]){const q=lift(cam,p,y);if(q&&Math.abs(q[0])<9&&Math.abs(q[2])<18.5)return true}return false}const q=lift(cam,p,cam.C[1]+1)||lift(cam,p,cam.C[1]-1);if(!q)return true;const d=[0,1,2].map(k=>q[k]-cam.C[k]),n=Math.hypot(...d);for(let r=2;r<70;r+=1.2){const y=cam.C[1]+d[1]/n*r;if(y<-.6||y>8.5)continue;if(Math.abs(cam.C[0]+d[0]/n*r)<9&&Math.abs(cam.C[2]+d[2]/n*r)<18.5)return true}return false},g=9*S,heat=new Map(),key=(p,dx,dy)=>((p[0]/g|0)+dx)+','+((p[1]/g|0)+dy);
 const out=fr.map(f=>({t:f.t,c:f.c.filter(e=>air(e.p))}));for(const f of out){const u=new Set(f.c.map(e=>key(e.p,0,0)));for(const k of u)heat.set(k,(heat.get(k)||0)+1)}const N=out.length;
 return out.map(f=>({t:f.t,c:f.c.map(e=>{let n=0,h=0;for(const o of f.c)if(o!==e&&Math.hypot(o.p[0]-e.p[0],o.p[1]-e.p[1])<48*S)n++;for(const dx of [-1,0,1])for(const dy of [-1,0,1])h+=heat.get(key(e.p,dx,dy))||0;return {...e,n,s:e.s-Math.min(4,n)*.32-Math.min(1.2,Math.max(0,h/N-.06)*4)}}).sort((a,b)=>b.s-a.s).slice(0,24)}))}
// 逐帧候选 -> 抛物线弧段。球在空中的影像局部是一条二次曲线，手脚和影子很难一直满足
function quad(q,t0){let s=[0,0,0,0,0],X=[0,0,0],Y=[0,0,0];for(const e of q){const d=e.t-t0;let k=1;for(let i=0;i<5;i++){s[i]+=k;if(i<3){X[i]+=k*e.p[0];Y[i]+=k*e.p[1]}k*=d}}const A=[[s[0],s[1],s[2]],[s[1],s[2],s[3]],[s[2],s[3],s[4]]],a=solve(A,X),b=solve(A,Y);return a&&b?{a,b,t0}:null}
const ev=(m,t)=>{const d=t-m.t0;return [m.a[0]+m.a[1]*d+m.a[2]*d*d,m.b[0]+m.b[1]*d+m.b[2]*d*d]};
function arcs(fr,W){const S=W/1280,N=fr.length,out=[],own=fr.map(()=>new Set()),dt=N>1?(fr[N-1].t-fr[0].t)/(N-1):1/30,K=Math.max(2,Math.round(.062/dt)),near=(f,p,g)=>{let b=null,d=g;f.c.forEach((c,i)=>{const e=Math.hypot(c.p[0]-p[0],c.p[1]-p[1]);if(e<d){d=e;b=i}});return b};
 const seeds=[];for(let i=0;i+2*K<N;i++){const A=fr[i],B=fr[i+K],C=fr[i+2*K];let best=[];A.c.forEach((a,ia)=>B.c.forEach((b,ib)=>{const d1=Math.hypot(b.p[0]-a.p[0],b.p[1]-a.p[1])/(B.t-A.t)/S;if(d1<35||d1>3200)return;C.c.forEach((c,ic)=>{const v1=[0,1].map(k=>(b.p[k]-a.p[k])/(B.t-A.t)),v2=[0,1].map(k=>(c.p[k]-b.p[k])/(C.t-B.t)),dv=Math.hypot(v2[0]-v1[0],v2[1]-v1[1])/S;if(dv>30+d1*.35)return;const m=quad([{t:A.t,p:a.p},{t:B.t,p:b.p},{t:C.t,p:c.p}],B.t);if(!m)return;let n=0,s=0;for(let f=i;f<=i+2*K;f++){const k=near(fr[f],ev(m,fr[f].t),2.6*S);if(k!=null){n++;s+=fr[f].c[k].s}}const need=K>2?2*K-1:2*K+1;if(n>=need)best.push({i,m,n,s:s/n,sc:n*(.6+s/n)})})}));best.sort((a,b)=>b.sc-a.sc);seeds.push(...best.slice(0,3))}
 seeds.sort((a,b)=>b.sc-a.sc);
 for(const s of seeds){let q=[];for(let f=s.i;f<=s.i+2*K;f++){const k=near(fr[f],ev(s.m,fr[f].t),2.6*S);if(k!=null)q.push({f,k,t:fr[f].t,p:fr[f].c[k].p,s:fr[f].c[k].s})}
  if(q.filter(e=>own[e.f].has(e.k)).length>q.length*.5)continue;
  for(const dir of [1,-1]){let miss=0,f=dir>0?q[q.length-1].f:q[0].f;const lim=Math.round(.12/dt);while(miss<=lim){f+=dir;if(f<0||f>=N)break;const w=Math.max(6,Math.round(.2/dt)),L=dir>0?q.slice(-w):q.slice(0,w),m=quad(L,L[0].t);if(!m)break;const k=near(fr[f],ev(m,fr[f].t),(3+miss*.7)*S);if(k==null){miss++;continue}miss=0;const e={f,k,t:fr[f].t,p:fr[f].c[k].p,s:fr[f].c[k].s};dir>0?q.push(e):q.unshift(e)}}
  const xs=q.map(e=>e.p[0]),ys=q.map(e=>e.p[1]),ext=Math.hypot(Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys))/S;if(ext<14)continue;q.forEach(e=>own[e.f].add(e.k));const span=q[q.length-1].f-q[0].f+1,ms=q.reduce((a,e)=>a+e.s,0)/q.length;out.push({q,sc:q.length*(q.length/span)*Math.max(.1,.5+ms)*Math.min(2.2,.4+ext/90)})}
 return out}
// 选一组时间上基本不重叠、总分最高的弧段
function track(fr,W){const all=arcs(fr,W),a=[...all].sort((x,y)=>x.q[x.q.length-1].t-y.q[y.q.length-1].t),best=[];let g=null;a.forEach((c,i)=>{const s=c.q[0].t;let b=null;for(let j=0;j<i;j++){const e=a[j].q[a[j].q.length-1].t;if(e<=s+.05&&(!b||best[j].v>b.v)&&a[j].q[0].t<s)b=best[j]}best[i]={v:c.sc+(b?b.v:0)-1.5,c,b};if(!g||best[i].v>g.v)g=best[i]});const r=[];for(;g;g=g.b)r.unshift(g.c.q);const o=r.flatMap((q,n)=>q.map(e=>({...e,n})));o.arcs=r;o.all=all.sort((a,b)=>b.sc-a.sc).map(a=>a.q);return o}
// 相邻弧段的交点就是击球或落地
function kinks(q,W){const S=W/1280,A=q.arcs||[],o=[];for(let i=1;i<A.length;i++){const a=A[i-1],b=A[i],t0=a[a.length-1].t,t1=b[0].t;if(t1-t0>.45)continue;const w=a=>Math.min(a.length,10),ma=quad(a.slice(-w(a)),t0),mb=quad(b.slice(0,w(b)),t1);if(!ma||!mb)continue;let best=null;for(let t=t0-.04;t<=t1+.04;t+=.001){const p=ev(ma,t),r=ev(mb,t),d=Math.hypot(p[0]-r[0],p[1]-r[1])/S+Math.max(0,t0-t,t-t1)*60;if(!best||d<best.d)best={d,t,p:[(p[0]+r[0])/2,(p[1]+r[1])/2]}}o.push({...best,sc:100,i});if(t1-t0>.06){o.push({t:t0,p:ev(ma,t0),i});o.push({t:t1,p:ev(mb,t1),i})}}return o.sort((a,b)=>a.t-b.t)}
// 任取两个断点当「击球 -> 落地」，算出三维轨迹投回画面，数它对上多少帧的候选点；对得最多的才是真的
async function pairs(cam,ks,fr,q,tick){const W=cam.W,S=W/1280,dt=(fr[fr.length-1].t-fr[0].t)/(fr.length-1),t00=fr[0].t,near=(f,p)=>{let b=null,d=1e9;for(const c of f.c){const e=Math.hypot(c.p[0]-p[0],c.p[1]-p[1]);if(e<d){d=e;b=c}}return [b,d]};
 const range=(a,b)=>fr.slice(Math.max(0,Math.ceil((a-t00)/dt)),Math.max(0,Math.floor((b-t00)/dt)+1));
 const match=(o,th,tb,g)=>{const r=[];for(const f of range(th+dt*.6,tb-dt*.4)){const s=proj(cam,at(o,f.t-th));if(!s)continue;const [c,d]=near(f,s);r.push({t:f.t,p:c&&d<g*S?c.p:null,d,s:c?c.s:0,w:c&&c.n>2?.55:1})}return r};
 const score=m=>m.reduce((s,e)=>s+(e.p?e.w??1:-.3),0);
 const ok=(A,B,v,free)=>A[2]*B[2]<0&&Math.abs(A[2]-B[2])>5&&Math.abs(B[2])<17&&Math.abs(B[0])<9&&Math.abs(A[0])<12&&Math.abs(A[2])<19&&A[1]>.05&&(free==2?A[1]<7.5:A[1]<3.4&&!(A[1]>1.9&&Math.abs(A[2])>12.7))&&norm(v)>5&&norm(v)<70;
 const out=[];
 // P = [落地时刻, 落点x, 落点z, 起点x, 起点y, 起点z]
 function fit(th,P,m,free){const n0=out.length,l0=P[6]||0;if(Math.abs(l0)<.002)fit1(th,P,m,free,.0004);const a=out.slice(n0).reduce((x,y)=>y.rms<x?y.rms:x,9);if(a>.75){fit1(th,P,m,free,.007);const o=out.splice(n0);const b=o.filter(e=>Math.abs(e.l)<.002),c=o.filter(e=>Math.abs(e.l)>=.002);for(const e of o){if(Math.abs(e.l)>=.002&&b.length&&!(e.rms<b[0].rms*.8||e.n>b[0].n*1.12))continue;e.sc*=1-Math.min(.2,Math.abs(e.l)*7);out.push(e)}}}
 function fit1(th,P,m,free,sg){P=P.length<7?[...P,0]:P;const tb0=P[0],run=P=>aim([P[3],P[4],P[5]],[P[1],.033,P[2]],P[0]-th,P[6]);let r=run(P),o=r.o,v=r.v;const it0=free?12:0;
  for(let it=0;it<it0+9;it++){const k0=it-it0,pts=m.filter(e=>e.p);if(pts.length<5)return;const res=(P,o)=>{const r=[];for(const e of pts){const s=proj(cam,at(o,Math.min(e.t-th,P[0]-th)))||[0,0];let a=(s[0]-e.p[0])/S,b=(s[1]-e.p[1])/S;r.push(a,b)}r.push(P[6]/sg,(P[0]-tb0)*(free?1:20),(P[4]-1)*(free==2?.3:free?.8:.25),(Math.abs(P[5])-12.2)*(free?.12:Math.abs(P[5])>12.2?.12:.03));return r};
   const r0=res(P,o),J=P.map((_,k)=>{const d=k==6?2e-5:k?1e-3:1e-4,Q=[...P];Q[k]+=d;return res(Q,run(Q).o).map((v,i)=>(v-r0[i])/d)}),lam=k0<0?.3:.02,M=J.map((x,i)=>J.map((y,j)=>{const s=x.reduce((s,v,k)=>s+v*y[k],0);return i==j?s*(1+lam*.1)+(i==6?1e-3:lam):s})),d=solve(M,J.map(x=>-x.reduce((s,v,k)=>s+v*r0[k],0)));if(!d)return;
   P=P.map((v,k)=>{const L=k==6?.006:k?2:.15;return v+Math.max(-L,Math.min(L,d[k]))});P[6]=Math.max(-.022,Math.min(.018,P[6]));P[4]=Math.max(.06,Math.min(free==2?7.4:3.3,P[4]));if(!(P[0]-th>.2&&P[0]-th<2.2)||P.some(v=>!isFinite(v)||Math.abs(v)>200&&v!==P[0]))return;r=run(P);o=r.o;v=r.v;if(k0>=-1)m=match(o,th,P[0],k0<2?7:k0<5?4.5:3)}
  const A=[P[3],P[4],P[5]],B=[P[1],.033,P[2]];if(!ok(A,B,v,free))return;const h=m.filter(e=>e.p),n=h.length;if(n<Math.max(7,m.length*.42))return;
  let net=null;for(let k=1;k<o.length;k++)if(o[k-1][3]*o[k][3]<=0)net=(o[k-1][2]+o[k][2])/2;if(!(net>.85))return;
  const last=h[n-1].t,hp=proj(cam,A),bp=proj(cam,B);if(!hp||!bp||h[0].t-th>.25)return;if(P[0]-last>.4*(P[0]-th))return;
  let H0=null;if(free==2&&A[1]<=2.9&&Math.abs(A[2])<=12.7)return;if(free==2)if(A[1]>2.9||A[1]>1.9&&Math.abs(A[2])>12.7){ // 看清时已在半空：顺着球路往回推到球员能打到的地方
   const bk=fly(A,v,-.8,40,P[6]);let k=1;for(;k<bk.length;k++){const q=bk[k];if(q[2]<.25||Math.abs(q[3])>14.5)break;if(q[2]<=1.15||Math.abs(q[3])>=12.2&&q[2]<2.7){H0=q;break}}if(!H0)return;th+=H0[0];A.splice(0,3,H0[1],H0[2],H0[3]);const z=proj(cam,A);if(!z||P[0]-th>2.3)return;hp.splice(0,3,...z)}
  const rms=Math.sqrt(h.reduce((s,e)=>s+e.d*e.d,0)/n)/S,ys=h.reduce((s,e)=>s+e.s,0)/n;if(rms>1.8)return;out.push({hit:{t:th,p:hp.slice(0,2)},bounce:{t:P[0],p:bp.slice(0,2)},h:A[1],l:P[6],guess:!!H0,seen:P[0]-last<Math.max(.13,dt*3.2),n,of:m.length,rms,sc:score(m)*(1-rms*.25)*Math.min(1.2,Math.max(.6,.6+ys*.4))*(P[0]-last<Math.max(.13,dt*3.2)?1:.72)*(.55+.45*n/m.length),near:!ks.some(k=>Math.abs(k.t-P[0])<.05)})}
 for(let i=0;i<ks.length;i++){if(tick)await tick(i/ks.length*.5);for(let j=i+1;j<ks.length;j++){const a=ks[i],b=ks[j],T=b.t-a.t;if(T<.25)continue;if(T>2)break;const B=lift(cam,b.p,.033);if(!B||Math.abs(B[2])>17||Math.abs(B[0])>9)continue;let best=null;
  for(let h=.3;h<=3.1;h+=.2){const A=lift(cam,a.p,h);if(!A)continue;const r=aim(A,B,T);if(!ok(A,B,r.v))continue;const m=match(r.o,a.t,b.t,7),sc=score(m);if(!best||sc>best.sc)best={A,B,sc,m,...r}}
  if(!best||best.m.filter(e=>e.p).length<Math.max(5,best.m.length*.3))continue;fit(a.t,[b.t,best.B[0],best.B[2],...best.A],best.m)}}
 const pick=()=>{out.sort((a,b)=>b.sc-a.sc);const r=[];for(const a of out)if(a.sc>6&&!(a.guess&&!a.seen)&&!r.some(b=>a.hit.t<b.bounce.t-.05&&b.hit.t<a.bounce.t-.05))r.push(a);return r};
 // 落点看不清时：只用一段飞行弧线反推
 const got=pick(),rest=((q&&q.all)||[]).filter(a=>a.length>=9&&!got.some(g=>Math.min(g.bounce.t,a[a.length-1].t)-Math.max(g.hit.t,a[0].t)>.4*(a[a.length-1].t-a[0].t))).slice(0,60);let ri=0;
 for(const a of rest){if(tick)await tick(.5+.5*ri++/rest.length);const s=a[0].t,e=a[a.length-1].t,th0=[...new Set([s-dt,...ks.filter(k=>k.t<=s+.02&&k.t>s-.2).slice(-1).map(k=>Math.min(k.t,s-dt*.5))])],pts=a.filter((_,i)=>i%Math.ceil(a.length/14)==0).map(e=>({t:e.t,p:e.p}));
  for(const th of th0)for(const dir of [1,-1])for(const [T,h] of [[.75,2.4],[1,1]]){if(e>th+T+.35)continue;const A=lift(cam,a[0].p,h),ax=A&&Math.abs(A[0])<9?A[0]:0;fit(th,[Math.max(th+T,e+.05),ax*.3,-dir*8,ax,h,dir*12.3],pts,1);if(e>th+.2)for(const dir of [1,-1])fit(s-dt*.5,[Math.max(th0[0]+.75,e+.05),0,-dir*8,(lift(cam,a[0].p,3)||[0])[0],3,dir*7],pts,2)}}
 // 往回逐帧延伸，找更早的击球时刻，再用更长的弧线重新拟合
 for(let round=0;round<3;round++)for(const g of pick()){if(g.done)continue;g.done=1;const s=shot(cam,g.hit,g.bounce,g.h,null,g.l);if(!s)continue;const o=fly(s.A,s.v,-.6,30,g.l).map(e=>[-e[0],e[1],e[2],e[3]]),F=range(g.hit.t-.6,g.hit.t-dt*.2).reverse();let n=0,k=0,best=null;for(const f of F){const d=g.hit.t-f.t,A=at(o,d);if(A[1]<.1||A[1]>3.1||Math.abs(A[2])>16.5||A[1]>1.9&&Math.abs(A[2])>12.3)break;const p=proj(cam,A);if(!p)break;k++;const [c,e]=near(f,p);if(e<(3.5+d*9)*S){n++;if(n>=k*.5)best={t:f.t,A}}else if(k-n>.3/dt)break}
  if(!best||n<2)continue;let th=best.t-dt*.5;const kk=ks.filter(k=>Math.abs(k.t-th)<.05).sort((a,b)=>Math.abs(a.t-th)-Math.abs(b.t-th))[0];if(kk)th=kk.t;const b0=out.length,A=at(o,Math.min(.6,g.hit.t-th)),q=fly(A,s.v,.1);const P=[g.bounce.t,s.B[0],s.B[2],...A,g.l],r=aim(A,s.B,g.bounce.t-th,g.l);fit(th,P,match(r.o,th,g.bounce.t,6));for(let i=b0;i<out.length;i++)out[i].sc=Math.max(out[i].sc,g.sc+.01)}
 // 高点击球（发球）：抛球阶段的球几乎不动，容易被算进来。逐帧推迟起点重新拟合，取误差明显变小的那个
 const fin=pick();for(let i=0;i<fin.length;i++){const g=fin[i];if(g.h<1.75)continue;let best=g,cost=g.rms+(1-g.n/g.of)*.3;for(let k=1;k*dt<.2;k++){const s=shot(cam,g.hit,g.bounce,g.h,null,g.l);if(!s)break;const th=g.hit.t+k*dt,A=at(s.o,k*dt),b0=out.length,r=aim(A,s.B,g.bounce.t-th,g.l);fit(th,[g.bounce.t,s.B[0],s.B[2],...A,g.l],match(r.o,th,g.bounce.t,6));for(const c of out.splice(b0)){const q=c.rms+k*dt*.6+(c.of?1-c.n/c.of:1)*.3;if(q<cost){cost=q;best=c}}}fin[i]=best}
 // 球还在往上走、却已经很高：真正的击球更早更低，被身体挡住没看见
 for(const g of fin){const s=shot(cam,g.hit,g.bounce,g.h,null,g.l);if(!s||s.v[1]<.8||g.h<1.45||Math.abs(s.A[2])>12.8)continue;const b=fly(s.A,s.v,-.45,45,g.l);for(let k=1;k<b.length;k++){const q=b[k];if(q[2]<=1.05||Math.abs(q[3])>=13){const p=proj(cam,q.slice(1));if(p){g.hit={t:g.hit.t+q[0],p:p.slice(0,2)};g.h=q[2];g.guess=true}break}}}
 return fin.filter(g=>!(g.guess&&!g.seen)).sort((a,b)=>a.hit.t-b.hit.t)}
if(typeof module!='undefined')module.exports={kinks,camera,proj,lift,shot,gray,noise,blobs,track,pairs,PRE};
