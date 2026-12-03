{
const $=id=>document.getElementById(id);
const D2R=Math.PI/180,R2D=180/Math.PI,PER=3600;
const reduce=matchMedia('(prefers-reduced-motion: reduce)').matches;

/* ---------- parameters (mm, rad/s, °) ---------- */
const PD=[
 {k:'r',lab:'크랭크 길이 OA = r',rg:[20,280,5,'mm']},
 {k:'d',lab:'O와 C 사이 거리 OC = d',rg:[120,500,5,'mm']},
 {k:'L',lab:'슬롯 막대 길이 CB = L',rg:[200,1000,5,'mm']},
 {k:'b',lab:'링크 길이 BD',note:'가정',rg:[40,400,5,'mm']},
 {k:'h',lab:'공구 가이드 높이 (C 기준)',note:'가정',rg:[200,1100,5,'mm']},
 {k:'w',lab:'크랭크 각속도 ω_OA',rg:[0.5,10,0.1,'rad/s']},
 {k:'th0',lab:'처음 크랭크 각 θ₀',rg:[0,360,1,'°']},
 {k:'rev',lab:'계산할 크랭크 회전 수',rg:[1,5,1,'바퀴']}
];
const BOOK={r:100,d:300,L:500,b:100,h:500,w:3,th0:30,rev:2,dir:1};
const PRE=[
 {n:'교재 문제 5/158',v:{},d:'r = 100, d = 300, CB = 500 mm, θ̇ = 3 rad/s. t = 0이 문제의 θ = 30° 순간이다.'},
 {n:'크랭크 짧게 (r = 50)',v:{r:50},d:'크랭크를 절반으로 줄이면 시간비가 1.24로 작아지고 행정 길이도 절반이 된다.'},
 {n:'크랭크 길게 (r = 200)',v:{r:200,L:600,h:520,b:200},d:'크랭크를 늘리면 시간비가 2.74로 커진다. 막대·링크 길이와 가이드 높이도 바꿔야 기구가 조립된다.'},
 {n:'반대로 회전',v:{dir:-1},d:'크랭크를 시계방향으로 돌리면 느린 행정의 방향이 오른쪽으로 바뀐다. 시간비는 같다.'},
 {n:'두 배 빠르게 (ω_OA = 6)',v:{w:6},d:'모든 시간이 절반이 되지만 시간비 1.55는 그대로다. 시간비는 치수로만 정해진다.'}
];
let V={...BOOK},preset=0;

/* ---------- validity ---------- */
function bad(v){
 if(v.r>=0.95*v.d)return '크랭크 OA가 OC보다 짧아야 막대가 왕복해요. (r < 0.95 d)';
 if(v.L<v.d+v.r+10)return '막대 CB가 짧아서 핀 A가 막대 끝을 벗어나요. (CB > OC + OA 필요)';
 const yBmin=v.L*Math.sqrt(v.d*v.d-v.r*v.r)/v.d,q=Math.max(Math.abs(v.h-v.L),Math.abs(v.h-yBmin));
 if(q>=0.97*v.b)return '링크 BD가 짧아서 공구가 가이드에 닿지 않아요. BD를 늘리거나 가이드 높이를 바꾸세요.';
 let mn=1;for(let k=0;k<360;k++){const th=k*D2R,xA=v.r*Math.cos(th),yA=v.d+v.r*Math.sin(th),p=Math.atan2(yA,xA),yB=v.L*Math.sin(p),qq=v.h-yB,Sq=Math.sqrt(v.b*v.b-qq*qq);mn=Math.min(mn,Math.abs(Math.cos(p)*qq/v.b-Math.sin(p)*(-Sq/v.b)))}
 if(mn<0.2)return '링크 BD가 막대 CB와 거의 일직선이 되는 자세(토글)가 생겨 공구가 멈칫해요. 가이드 높이나 BD 길이를 바꾸세요.';
 return null;
}

/* ---------- kinematics ---------- */
let S=null,K=null;
function kin(v,t){
 const W=v.dir*v.w,th=v.th0*D2R+W*t,s=Math.sin(th),c=Math.cos(th),r=v.r,d=v.d,L=v.L,b=v.b,h=v.h;
 const xA=r*c,yA=d+r*s,rho2=r*r+d*d+2*r*d*s,rho=Math.sqrt(rho2),ps=Math.atan2(yA,xA),sp=Math.sin(ps),cp=Math.cos(ps);
 const pd=r*W*(r+d*s)/rho2,pdd=r*W*W*d*c*(d*d-r*r)/(rho2*rho2),rhod=r*d*c*W/rho;
 const xB=L*cp,yB=L*sp,vBx=-L*pd*sp,vBy=L*pd*cp,aBx=-L*pdd*sp-L*pd*pd*cp,aBy=L*pdd*cp-L*pd*pd*sp;
 const q=h-yB,Sq=Math.sqrt(Math.max(0,b*b-q*q)),xD=xB-Sq,wBD=vBy/Sq,vD=vBx-wBD*q,aBD=(aBy-wBD*wBD*q)/Sq,aD=aBx-aBD*q+wBD*wBD*Sq;
 return {th,s,c,W,xA,yA,vAx:-r*s*W,vAy:r*c*W,aAx:-r*c*W*W,aAy:-r*s*W*W,rho,ps,pd,pdd,rhod,xB,yB,vBx,vBy,aBx,aBy,q,Sq,xD,yD:h,wBD,vD,aBD,aD,slow:(r+d*s)>0};
}
function posD(v,t){return kin(v,t).xD}
function simulate(){
 const v={...V},Trev=2*Math.PI/v.w,n=v.rev*PER+1,dt=Trev/PER,F=()=>new Float64Array(n);
 const T=F(),XD=F(),VD=F(),AD=F(),VDn=F(),ADn=F(),XB=F(),YB=F(),XA=F(),YA=F(),SL=new Uint8Array(n);
 let vm=0,am=0;
 for(let i=0;i<n;i++){
  const t=i*dt,k=kin(v,t);T[i]=t;XD[i]=k.xD;VD[i]=k.vD;AD[i]=k.aD;XB[i]=k.xB;YB[i]=k.yB;XA[i]=k.xA;YA[i]=k.yA;SL[i]=k.slow?1:0;
  const hv=1e-6,ha=1e-4;VDn[i]=(posD(v,t+hv)-posD(v,t-hv))/(2*hv);ADn[i]=(posD(v,t+ha)-2*k.xD+posD(v,t-ha))/(ha*ha);
  vm=Math.max(vm,Math.hypot(k.vAx,k.vAy),Math.hypot(k.vBx,k.vBy),Math.abs(k.vD));am=Math.max(am,Math.hypot(k.aAx,k.aAy),Math.hypot(k.aBx,k.aBy),Math.abs(k.aD));
 }
 S={v,n,dt,Trev,T,XD,VD,AD,VDn,ADn,XB,YB,XA,YA,SL,vm,am};stats();
}
function stats(){
 const {v,n,T,VD,XD,SL,dt}=S,t={},m={},k0=kin(v,0),hv=1e-6;
 const f=(fn)=>(fn(hv)-fn(-hv))/(2*hv);
 t.vB=Math.hypot(k0.vBx,k0.vBy);m.vB=Math.hypot(f(x=>kin(v,x).xB),f(x=>kin(v,x).yB));
 t.wCB=k0.pd;m.wCB=f(x=>kin(v,x).ps);
 t.vD=k0.vD;m.vD=f(x=>posD(v,x));
 const ICx=k0.xB-k0.vBy/k0.wBD,ICy=k0.yB+k0.vBx/k0.wBD;t.vDic=Math.abs(k0.wBD)>1e-12?-k0.wBD*(k0.yD-ICy):null;
 t.aD=k0.aD;const ha=1e-4;m.aD=(posD(v,ha)-2*k0.xD+posD(v,-ha))/(ha*ha);
 const be=Math.asin(v.r/v.d);t.slowDeg=180+2*be*R2D;t.fastDeg=180-2*be*R2D;t.Ts=(Math.PI+2*be)/v.w;t.Tf=(Math.PI-2*be)/v.w;t.ratio=t.Ts/t.Tf;
 t.stroke=2*v.L*v.r/v.d;t.vr=(v.d+v.r)/(v.d-v.r);t.vslow=v.L*v.r*v.w/(v.d+v.r);t.vfast=v.L*v.r*v.w/(v.d-v.r);
 // measured strokes from sign changes of v_D
 const zc=[];for(let i=1;i<n;i++){if((VD[i-1]>0)!==(VD[i]>0)){const fr=VD[i-1]/(VD[i-1]-VD[i]);zc.push(T[i-1]+fr*dt)}}
 m.Ts=null;m.Tf=null;for(let j=1;j<zc.length;j++){const mid=Math.min(n-1,Math.round((zc[j-1]+zc[j])/2/dt)),dur=zc[j]-zc[j-1];if(SL[mid]){if(m.Ts==null)m.Ts=dur}else{if(m.Tf==null)m.Tf=dur}}
 m.ratio=m.Ts&&m.Tf?m.Ts/m.Tf:null;
 let mn=1e18,mx=-1e18,vs=0,vf=0;for(let i=0;i<n;i++){mn=Math.min(mn,XD[i]);mx=Math.max(mx,XD[i]);if(SL[i])vs=Math.max(vs,Math.abs(VD[i]));else vf=Math.max(vf,Math.abs(VD[i]))}
 m.stroke=mx-mn;m.vslow=vs;m.vfast=vf;m.vr=vs>0?vf/vs:null;m.xmin=mn;m.xmax=mx;
 m.dirSlow=(()=>{for(let i=0;i<n;i++)if(SL[i]&&Math.abs(VD[i])>1e-6)return VD[i]<0?'왼쪽':'오른쪽';return '—'})();
 K={t,m,k0,zc};
}

/* ---------- formatting & colours ---------- */
const fm=(x,d=2)=>{if(x==null||!isFinite(x))return '—';const v=Math.abs(x)<0.5*10**-d?0:x;return v.toFixed(d).replace('-','−')};
const probe=document.createElement('span');probe.style.display='none';document.body.appendChild(probe);
let C={};
function cols(){const g=v=>{probe.style.color=`var(${v})`;return getComputedStyle(probe).color};
 C={bg:g('--bg'),ink:g('--ink'),muted:g('--muted'),line:g('--line'),bar:g('--bar'),barl:g('--barline'),crank:g('--crank'),tool:g('--tool'),guide:g('--guide'),grid:g('--grid'),v:g('--c-v'),a:g('--c-a'),f:g('--c-f'),ic:g('--c-ic'),slow:g('--slow'),fast:g('--fast'),s3:g('--s3')}}

/* ---------- layers ---------- */
const LY=[
 {k:'v',n:'속도 v',c:'--c-v',on:1},{k:'a',n:'가속도 a',c:'--c-a',on:0},{k:'w',n:'각속도 (크랭크·CB·BD)',c:'--c-v',on:1},
 {k:'arc',n:'절삭·귀환 호',c:'--slow',on:1},{k:'ext',n:'막대 양 끝 위치',c:'--muted',on:1},
 {k:'pin',n:'핀 A 속도 분해',c:'--c-v',on:0},{k:'ic',n:'링크 BD 순간중심',c:'--c-ic',on:0},{k:'tr',n:'궤적',c:'--ink',on:1}
];
const lay={};
$('layers').innerHTML=LY.map(l=>`<label><input type="checkbox" id="ly-${l.k}" ${l.on?'checked':''}><span class="sw" style="background:var(${l.c})"></span>${l.n}</label>`).join('');
LY.forEach(l=>{lay[l.k]=!!l.on;$('ly-'+l.k).addEventListener('change',e=>{lay[l.k]=e.target.checked;dirty=true})});

/* ---------- stage ---------- */
const cv=$('cv');let ctx,CW=0,CH=0,sc=1,X=x=>x,Y=y=>y;
function sizeCv(c){const r=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=Math.max(1,Math.round(r.width*d));c.height=Math.max(1,Math.round(r.height*d));const x=c.getContext('2d');x.setTransform(d,0,0,d,0,0);return [x,r.width,r.height]}
function fitStage(){[ctx,CW,CH]=sizeCv(cv);dirty=true}
function view(){
 const v=S.v,m=K.m,pad=14,top=48;
 const x0=Math.min(m.xmin-0.1*v.L,-v.r-0.1*v.L,-v.L*v.r/v.d-0.05*v.L),x1=Math.max(v.L*v.r/v.d+0.22*v.L,v.r+0.1*v.L),y0=-0.1*v.L,y1=Math.max(v.h,v.L)+0.12*v.L;
 sc=Math.min((CW-2*pad)/(x1-x0),(CH-pad-top)/(y1-y0));
 const ox=CW/2-sc*(x0+x1)/2,oy=top+sc*y1+((CH-pad-top)-sc*(y1-y0))/2;X=x=>ox+sc*x;Y=y=>oy-sc*y;
}
const FONT='600 13px "IBM Plex Sans KR",system-ui,sans-serif';
function txt(s,x,y,al='left',bl='middle',col=C.ink,font=FONT){ctx.font=font;ctx.textAlign=al;ctx.textBaseline=bl;ctx.lineJoin='round';ctx.lineWidth=4;ctx.strokeStyle=C.bg;ctx.strokeText(s,x,y);ctx.fillStyle=col;ctx.fillText(s,x,y)}
function head(x,y,ux,uy,h,w,c){ctx.fillStyle=c;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x-ux*h-uy*w,y-uy*h+ux*w);ctx.lineTo(x-ux*h+uy*w,y-uy*h-ux*w);ctx.closePath();ctx.fill()}
function arrow(x0,y0,dx,dy,c,o={}){
 const len=Math.hypot(dx,dy);if(len<3)return;
 const ux=dx/len,uy=dy/len,x1=x0+dx,y1=y0+dy,h=Math.min(11,len*0.5),w=h*0.5;
 ctx.save();ctx.strokeStyle=c;ctx.lineWidth=o.w||2.4;ctx.lineCap='round';if(o.dash)ctx.setLineDash(o.dash);
 ctx.beginPath();ctx.moveTo(x0,y0);ctx.lineTo(x1-ux*h*0.7,y1-uy*h*0.7);ctx.stroke();ctx.setLineDash([]);
 head(x1,y1,ux,uy,h,w,c);if(o.dbl&&len>18)head(x1-ux*h*0.75,y1-uy*h*0.75,ux,uy,h,w,c);ctx.restore();
 if(o.lab&&o.mid){let nx=-uy,ny=ux;if(nx<0||(Math.abs(nx)<0.2&&ny<0)){nx=-nx;ny=-ny}txt(o.lab,x0+dx/2+nx*10,y0+dy/2+ny*10,nx>0.3?'left':nx<-0.3?'right':'center',ny>0.3?'top':ny<-0.3?'bottom':'middle')}
 else if(o.lab){const al=ux>0.35?'left':ux<-0.35?'right':'center',bl=uy>0.35?'top':uy<-0.35?'bottom':'middle',g=7+Math.max(0,24-len)*0.6;txt(o.lab,x1+ux*g,y1+uy*g,al,bl)}
}
function arcArrow(cx,cy,r,a0,sweep,cw,c,lab){
 const a1=cw?a0+sweep:a0-sweep;ctx.save();ctx.strokeStyle=c;ctx.lineWidth=2.2;ctx.beginPath();ctx.arc(cx,cy,r,a0,a1,!cw);ctx.stroke();
 const tx=cw?-Math.sin(a1):Math.sin(a1),ty=cw?Math.cos(a1):-Math.cos(a1);head(cx+r*Math.cos(a1),cy+r*Math.sin(a1),tx,ty,10,5,c);ctx.restore();
 const am=a0+(cw?1:-1)*sweep*0.5;txt(lab,cx+(r+10)*Math.cos(am),cy+(r+10)*Math.sin(am),Math.cos(am)>0.2?'left':Math.cos(am)<-0.2?'right':'center','middle');
}
function pinSupport(x,y,s){ctx.fillStyle=C.bar;ctx.strokeStyle=C.barl;ctx.lineWidth=1.4;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x-s,y+s*1.4);ctx.lineTo(x+s,y+s*1.4);ctx.closePath();ctx.fill();ctx.stroke();
 ctx.strokeStyle=C.guide;ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(x-s*1.5,y+s*1.4);ctx.lineTo(x+s*1.5,y+s*1.4);for(let k=-s*1.5;k<s*1.5;k+=6){ctx.moveTo(x+k,y+s*1.4);ctx.lineTo(x+k-5,y+s*1.4+6)}ctx.stroke()}
function pin(x,y,r=6){ctx.fillStyle=C.bg;ctx.strokeStyle=C.barl;ctx.lineWidth=2;ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2);ctx.fill();ctx.stroke();ctx.fillStyle=C.barl;ctx.beginPath();ctx.arc(x,y,r*0.35,0,Math.PI*2);ctx.fill()}
function link(x0,y0,x1,y1,w,fill){ctx.lineCap='round';ctx.strokeStyle=C.barl;ctx.lineWidth=w+3;ctx.beginPath();ctx.moveTo(x0,y0);ctx.lineTo(x1,y1);ctx.stroke();ctx.strokeStyle=fill;ctx.lineWidth=w;ctx.stroke()}
function drawStage(i){
 if(!ctx||!S)return;view();const v=S.v,k=kin(v,S.T[i]),m=K.m,L=v.L;
 ctx.clearRect(0,0,CW,CH);ctx.fillStyle=C.bg;ctx.fillRect(0,0,CW,CH);
 ctx.strokeStyle=C.grid;ctx.lineWidth=1;const gs=sc*50;if(gs>8){ctx.beginPath();for(let x=((X(0)%gs)+gs)%gs;x<CW;x+=gs){ctx.moveTo(x,0);ctx.lineTo(x,CH)}for(let y=((Y(0)%gs)+gs)%gs;y<CH;y+=gs){ctx.moveTo(0,y);ctx.lineTo(CW,y)}ctx.stroke()}
 const Cx=X(0),Cy=Y(0),Ox=X(0),Oy=Y(v.d),Ax=X(k.xA),Ay=Y(k.yA),Bx=X(k.xB),By=Y(k.yB),Dx=X(k.xD),Dy=Y(v.h);
 const bh=Math.max(11,Math.min(20,sc*0.035*L)),bw=bh*1.6;
 // guide rails
 const gx0=X(m.xmin)-bw-0.06*L*sc,gx1=X(m.xmax)+bw+0.06*L*sc;ctx.strokeStyle=C.guide;ctx.lineWidth=1.6;
 for(const [yy,sg] of [[Dy-bh-2,-1],[Dy+bh+2,1]]){ctx.beginPath();ctx.moveTo(gx0,yy);ctx.lineTo(gx1,yy);ctx.stroke();ctx.save();ctx.lineWidth=1;ctx.beginPath();for(let x=gx0;x<gx1;x+=9){ctx.moveTo(x,yy);ctx.lineTo(x-6,yy+sg*7)}ctx.stroke();ctx.restore()}
 // stroke ends
 for(const xx of [m.xmin,m.xmax]){ctx.save();ctx.strokeStyle=C.muted;ctx.setLineDash([3,3]);ctx.beginPath();ctx.moveTo(X(xx),Dy-bh-14);ctx.lineTo(X(xx),Dy+bh+14);ctx.stroke();ctx.restore()}
 txt(`행정 길이 ${fm(m.stroke,0)} mm (점선 사이)`,CW-12,16,'right','middle',C.muted,'400 13px "IBM Plex Sans KR",sans-serif');
 // crank circle arcs
 const be=Math.asin(v.r/v.d),t1=-be,t2=Math.PI+be,Rp=sc*v.r;
 if(lay.arc){
  ctx.save();ctx.lineWidth=5;ctx.lineCap='round';ctx.globalAlpha=0.55;
  ctx.strokeStyle=C.slow;ctx.beginPath();ctx.arc(Ox,Oy,Rp,-t2,-t1,false);ctx.stroke();
  ctx.strokeStyle=C.fast;ctx.beginPath();ctx.arc(Ox,Oy,Rp,-t1,-t2+2*Math.PI,false);ctx.stroke();ctx.restore();
  const lx=Ox-Rp-Math.max(14,0.12*L*sc);
  txt(`절삭 호 ${fm(K.t.slowDeg,1)}°`,lx,Oy-Rp*0.55,'right','middle',C.slow,'700 13px "IBM Plex Sans KR",sans-serif');
  txt(`귀환 호 ${fm(K.t.fastDeg,1)}°`,lx,Oy+Rp*0.55,'right','middle',C.fast,'700 13px "IBM Plex Sans KR",sans-serif');
 }else{ctx.save();ctx.strokeStyle=C.muted;ctx.setLineDash([4,4]);ctx.beginPath();ctx.arc(Ox,Oy,Rp,0,Math.PI*2);ctx.stroke();ctx.restore()}
 if(lay.ext){ctx.save();ctx.strokeStyle=C.muted;ctx.lineWidth=1.2;ctx.setLineDash([6,5]);for(const tt of [t1,t2]){const xa=v.r*Math.cos(tt),ya=v.d+v.r*Math.sin(tt),p=Math.atan2(ya,xa);ctx.beginPath();ctx.moveTo(Cx,Cy);ctx.lineTo(X(L*Math.cos(p)),Y(L*Math.sin(p)));ctx.stroke();ctx.fillStyle=C.muted;ctx.beginPath();ctx.arc(X(xa),Y(ya),3,0,Math.PI*2);ctx.fill()}ctx.restore()}
 // trails
 if(lay.tr){ctx.save();ctx.lineWidth=2.2;let prev=null;const st=Math.max(1,Math.floor(i/900));for(let j=0;j<=i;j+=st){const x=X(S.XB[j]),y=Y(S.YB[j]),col=S.SL[j]?C.slow:C.fast;if(prev){ctx.strokeStyle=col;ctx.beginPath();ctx.moveTo(prev[0],prev[1]);ctx.lineTo(x,y);ctx.stroke()}prev=[x,y]}ctx.restore()}
 // supports
 pinSupport(Cx,Cy+2,Math.max(9,sc*0.03*L));pinSupport(Ox,Oy+2,Math.max(9,sc*0.03*L));
 // slotted bar CB
 const ux=Math.cos(k.ps),uy=-Math.sin(k.ps),nx=-uy,ny=ux,wb=Math.max(16,Math.min(30,sc*0.06*L));
 ctx.save();ctx.translate(Cx,Cy);ctx.rotate(Math.atan2(uy,ux));
 const len=sc*L;ctx.fillStyle=C.bar;ctx.strokeStyle=C.barl;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(0,-wb/2);ctx.lineTo(len,-wb/2*0.8);ctx.arc(len,0,wb*0.4,-Math.PI/2,Math.PI/2);ctx.lineTo(0,wb/2);ctx.arc(0,0,wb/2,Math.PI/2,Math.PI*1.5);ctx.closePath();ctx.fill();ctx.stroke();
 const s0=sc*(v.d-v.r)-wb*0.5,s1=sc*(v.d+v.r)+wb*0.5,sw=wb*0.42;ctx.fillStyle=C.bg;ctx.beginPath();ctx.moveTo(s0,-sw/2);ctx.lineTo(s1,-sw/2);ctx.arc(s1,0,sw/2,-Math.PI/2,Math.PI/2);ctx.lineTo(s0,sw/2);ctx.arc(s0,0,sw/2,Math.PI/2,Math.PI*1.5);ctx.closePath();ctx.fill();ctx.stroke();
 ctx.translate(sc*k.rho,0);ctx.fillStyle=C.tool;ctx.strokeStyle=C.barl;ctx.lineWidth=1.4;ctx.fillRect(-sw*0.9,-sw*0.62,sw*1.8,sw*1.24);ctx.strokeRect(-sw*0.9,-sw*0.62,sw*1.8,sw*1.24);ctx.restore();
 // crank
 const wc=Math.max(9,Math.min(16,sc*0.03*L));link(Ox,Oy,Ax,Ay,wc,C.crank);pin(Ox,Oy,6);pin(Ax,Ay,5);
 // link BD and tool
 link(Bx,By,Dx,Dy,wc,C.bar);
 ctx.fillStyle=C.tool;ctx.strokeStyle=C.barl;ctx.lineWidth=1.6;ctx.fillRect(Dx-bw,Dy-bh,bw*2,bh*2);ctx.strokeRect(Dx-bw,Dy-bh,bw*2,bh*2);
 pin(Bx,By,6);pin(Dx,Dy,6);pin(Cx,Cy,6);
 // labels
 const L15='700 15px "IBM Plex Sans KR",sans-serif';
 txt('O',Ox-12,Oy-4,'right','bottom',C.ink,L15);txt('C',Cx+12,Cy-4,'left','bottom',C.ink,L15);txt('A',Ax+nx*16,Ay+ny*16,'center','middle',C.ink,L15);
 txt('B',Bx+12,By-12,'left','bottom',C.ink,L15);txt('D',Dx,Dy,'center','middle',C.ink,L15);
 // theta arc
 ctx.strokeStyle=C.muted;ctx.lineWidth=1.2;ctx.setLineDash([3,3]);ctx.beginPath();ctx.moveTo(Ox,Oy);ctx.lineTo(Ox+Rp+18,Oy);ctx.stroke();ctx.setLineDash([]);
 const thn=((k.th%(2*Math.PI))+2*Math.PI)%(2*Math.PI);ctx.beginPath();ctx.arc(Ox,Oy,Rp*0.45,0,-thn,true);ctx.stroke();
 txt('θ',Ox+(Rp*0.45+10)*Math.cos(-thn/2),Oy+(Rp*0.45+10)*Math.sin(-thn/2),'center','middle',C.ink);
 // IC of BD
 if(lay.ic){
  if(Math.abs(k.wBD)>1e-9){const ix=k.xB-k.vBy/k.wBD,iy=k.yB+k.vBx/k.wBD,dist=Math.hypot(ix-k.xB,iy-k.yB);
   if(dist<2.2*L){const Ix=X(ix),Iy=Y(iy);ctx.save();ctx.strokeStyle=C.ic;ctx.lineWidth=1.3;ctx.setLineDash([5,4]);ctx.beginPath();ctx.moveTo(Bx,By);ctx.lineTo(Ix,Iy);ctx.lineTo(Dx,Dy);ctx.stroke();ctx.restore();ctx.fillStyle=C.ic;ctx.beginPath();ctx.arc(Ix,Iy,5,0,Math.PI*2);ctx.fill();txt('BD의 순간중심',Ix+8,Iy,'left','middle')}
   else txt(`BD의 순간중심은 ${fm(dist/1000,1)} m 밖 (링크가 거의 병진)`,12,CH-34,'left','middle',C.ic)}
  else txt('ω_BD = 0: 링크 BD가 순간적으로 병진',12,CH-34,'left','middle',C.ic);
 }
 // vectors
 const lv=S.vm>1e-9?0.3*L*sc/S.vm:0,la=S.am>1e-9?0.3*L*sc/S.am:0;
 if(lay.pin){arrow(Ax,Ay,ux*k.rhod*lv,uy*k.rhod*lv,C.v,{lab:'미끄럼 ρ̇',w:1.8,dash:[6,3],mid:1});arrow(Ax,Ay,nx*k.rho*k.pd*lv,ny*k.rho*k.pd*lv,C.v,{lab:'ρω_CB',w:1.8,dash:[6,3],mid:1})}
 if(lay.v){arrow(Ax,Ay,k.vAx*lv,-k.vAy*lv,C.v,{lab:'v_A'});arrow(Bx,By,k.vBx*lv,-k.vBy*lv,C.v,{lab:`v_B ${fm(Math.hypot(k.vBx,k.vBy),0)}`,w:3,mid:1});arrow(Dx,Dy-bh-17,k.vD*lv,0,C.v,{lab:`v_D ${fm(Math.abs(k.vD),0)}`,w:3})}
 if(lay.a){arrow(Ax,Ay,k.aAx*la,-k.aAy*la,C.a,{lab:'a_A',dbl:1});arrow(Bx,By,k.aBx*la,-k.aBy*la,C.a,{lab:'a_B',dbl:1});arrow(Dx,Dy+bh+17,k.aD*la,0,C.a,{lab:`a_D ${fm(Math.abs(k.aD),0)}`,dbl:1})}
 if(lay.w){
  arcArrow(Ox,Oy,Math.max(16,Rp*0.28),k.W<0?-Math.PI*0.1:Math.PI*0.6,Math.PI*0.7,k.W<0,C.v,`ω_OA ${fm(Math.abs(k.W),1)}`);
  if(Math.abs(k.pd)>1e-4)arcArrow(Cx,Cy,22,k.pd<0?Math.PI*0.85:Math.PI*1.4,Math.PI*0.55,k.pd<0,C.v,`ω_CB ${fm(Math.abs(k.pd),2)}`);
  if(Math.abs(k.wBD)>1e-4){const mx=(Bx+Dx)/2,my=(By+Dy)/2;arcArrow(mx,my,16,k.wBD<0?Math.PI*0.15:Math.PI*0.85,Math.PI*0.7,k.wBD<0,C.v,`ω_BD ${fm(Math.abs(k.wBD),2)}`)}
 }
 // HUD
 txt(`t = ${S.T[i].toFixed(3)} s   θ = ${fm(((k.th*R2D)%360+360)%360,1)}°`,12,16,'left','middle',C.ink,L15);
 txt(k.slow?`절삭 행정 (느림) · 공구가 ${m.dirSlow}으로`:`귀환 행정 (빠름)`,12,38,'left','middle',k.slow?C.slow:C.fast,'700 14px "IBM Plex Sans KR",sans-serif');
 txt('화살표 길이: 이번 실행의 최댓값 기준 비례 (단위 mm/s, mm/s²)',CW-12,CH-10,'right','bottom',C.muted,'400 13px "IBM Plex Sans KR",sans-serif');
}

/* ---------- readouts ---------- */
function readouts(i){
 const v=S.v,k=kin(v,S.T[i]);
 const ang=(x,y)=>Math.hypot(x,y)<1e-6?'—':fm(Math.atan2(y,x)*R2D,0)+'°';
 const rows=[['A (핀)',k.vAx,k.vAy,k.aAx,k.aAy],['B',k.vBx,k.vBy,k.aBx,k.aBy],['D (공구)',k.vD,0,k.aD,0]];
 $('ro').innerHTML=`<thead><tr><th>점</th><th>|v| (mm/s)</th><th>v 방향</th><th>|a| (mm/s²)</th><th>a 방향</th></tr></thead><tbody>`+
  rows.map(([n,vx,vy,ax,ay])=>`<tr><td>${n}</td><td>${fm(Math.hypot(vx,vy),1)}</td><td>${ang(vx,vy)}</td><td>${fm(Math.hypot(ax,ay),0)}</td><td>${ang(ax,ay)}</td></tr>`).join('')+'</tbody>';
 const cl=k.slow?'slow':'fast';
 $('hud').innerHTML=[
  [k.slow?'절삭 (느림)':'귀환 (빠름)','지금 행정',cl],[fm(((k.th*R2D)%360+360)%360,1)+'°','크랭크 각 θ',''],
  [fm(Math.hypot(k.vBx,k.vBy),1)+' mm/s','|v_B|',''],[fm(k.vD,1)+' mm/s','v_D (+ 오른쪽)',cl],
  [fm(k.pd,3)+' rad/s','ω_CB (+ 반시계)',''],[fm(k.rhod,1)+' mm/s','핀 A의 미끄럼 속도','']
 ].map(([b,l,c])=>`<div><b class="${c}">${b}</b><small>${l}</small></div>`).join('');
}

/* ---------- charts ---------- */
const CHS=['ch1','ch2','ch3'].map(id=>({fig:$(id),b:$(id).querySelector('.b'),o:$(id).querySelector('.o'),tip:$(id).querySelector('.tip'),hover:null}));
function nice(lo,hi,n){const sp=hi-lo||1,s0=sp/n,mg=10**Math.floor(Math.log10(s0)),r=s0/mg,st=(r<1.5?1:r<3?2:r<7?5:10)*mg;const a=Math.floor(lo/st)*st,b=Math.ceil(hi/st)*st,t=[];for(let v=a;v<=b+st*1e-6;v+=st)t.push(+v.toFixed(10));return {a,b,t}}
function chartDef(j){
 if(j===0)return {u:'mm',s:[{n:'x_D',d:S.XD,c:C.ink,cv:'--ink',w:2.5}],hl:[]};
 if(j===1)return {u:'mm/s',s:[{n:'공식 (5.4)',d:S.VD,c:C.ink,cv:'--ink',w:4},{n:'위치 수치미분',d:S.VDn,c:C.s3,cv:'--s3',dash:[3,4],w:2}],hl:[{y:0}]};
 return {u:'mm/s²',s:[{n:'공식 (5.6)',d:S.AD,c:C.ink,cv:'--ink',w:4},{n:'위치 수치미분',d:S.ADn,c:C.s3,cv:'--s3',dash:[3,4],w:2}],hl:[{y:0}]};
}
function drawChart(j){
 const ch=CHS[j],df=chartDef(j),[c,W,H]=sizeCv(ch.b),m={l:58,r:12,t:12,b:30};
 Object.assign(ch,{W,H,m,df});c.clearRect(0,0,W,H);
 let lo=1e18,hi=-1e18;const n=S.n,tEnd=S.T[n-1];
 df.s.forEach(s=>{for(let i=0;i<n;i++){lo=Math.min(lo,s.d[i]);hi=Math.max(hi,s.d[i])}});df.hl.forEach(h=>{lo=Math.min(lo,h.y);hi=Math.max(hi,h.y)});
 if(hi-lo<1e-9){hi+=1;lo-=1}
 const ny=nice(lo,hi,H<200?3:5),xt=nice(0,tEnd,W<360?3:5);
 const xs=t=>m.l+(W-m.l-m.r)*t/tEnd,ys=v=>m.t+(H-m.t-m.b)*(1-(v-ny.a)/(ny.b-ny.a));Object.assign(ch,{xs,ys});
 // stroke shading
 c.globalAlpha=0.12;let i0=0;for(let i=1;i<=n;i++){if(i===n||S.SL[i]!==S.SL[i0]){c.fillStyle=S.SL[i0]?C.slow:C.fast;c.fillRect(xs(S.T[i0]),m.t,xs(S.T[i-1])-xs(S.T[i0]),H-m.t-m.b);i0=i}}c.globalAlpha=1;
 c.font='13px "IBM Plex Sans KR",sans-serif';c.fillStyle=C.muted;c.strokeStyle=C.grid;c.lineWidth=1;
 const dd=Math.abs(ny.t[1]-ny.t[0])<1?1:0;c.textAlign='right';c.textBaseline='middle';ny.t.forEach(v=>{const y=ys(v);c.beginPath();c.moveTo(m.l,y);c.lineTo(W-m.r,y);c.stroke();c.fillText(fm(v,dd),m.l-6,y)});
 c.textAlign='center';c.textBaseline='top';xt.t.forEach(v=>{if(v>tEnd+1e-9)return;c.fillText(fm(v,xt.t[1]-xt.t[0]<1?1:0)+' s',xs(v),H-m.b+6)});
 c.save();c.translate(12,m.t+(H-m.t-m.b)/2);c.rotate(-Math.PI/2);c.textBaseline='middle';c.fillText(df.u,0,0);c.restore();
 df.hl.forEach(h=>{const y=ys(h.y);c.strokeStyle=C.muted;c.beginPath();c.moveTo(m.l,y);c.lineTo(W-m.r,y);c.stroke()});
 df.s.forEach(s=>{c.strokeStyle=s.c;c.lineWidth=s.w||2;c.lineJoin='round';c.lineCap='round';if(s.dash)c.setLineDash(s.dash);c.beginPath();const st=Math.max(1,Math.floor(n/(W*2)));for(let i=0;i<n;i+=st){const x=xs(S.T[i]),y=ys(s.d[i]);i?c.lineTo(x,y):c.moveTo(x,y)}c.lineTo(xs(S.T[n-1]),ys(s.d[n-1]));c.stroke();c.setLineDash([])});
 $('lg'+(j+1)).innerHTML=(df.s.length>1?df.s.map(s=>`<span><span class="sw" style="background:var(${s.cv})"></span>${s.n}</span>`).join(''):'')+'<span><span class="blk" style="background:var(--slow)"></span>절삭 (느림)</span><span><span class="blk" style="background:var(--fast)"></span>귀환 (빠름)</span>';
}
function drawOverlay(j,i){
 const ch=CHS[j];if(!ch.xs)return;const c=ch.o.getContext('2d'),W=ch.W,H=ch.H,d=devicePixelRatio||1;
 if(ch.o.width!==Math.round(W*d)||ch.o.height!==Math.round(H*d)){ch.o.width=Math.round(W*d);ch.o.height=Math.round(H*d)}
 c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,W,H);
 const cur=(ii,col,w)=>{const x=ch.xs(S.T[ii]);c.strokeStyle=col;c.lineWidth=w;c.beginPath();c.moveTo(x,ch.m.t);c.lineTo(x,H-ch.m.b);c.stroke();
  ch.df.s.forEach(s=>{c.fillStyle=s.c;c.strokeStyle=C.bg;c.lineWidth=2;c.beginPath();c.arc(x,ch.ys(s.d[ii]),4.5,0,Math.PI*2);c.fill();c.stroke()})};
 cur(i,C.ink,1.5);
 if(ch.hover!=null){const h=ch.hover;cur(h,C.muted,1);const x=ch.xs(S.T[h]);ch.tip.style.display='block';
  const th=((kin(S.v,S.T[h]).th*R2D)%360+360)%360;
  ch.tip.innerHTML=`t = ${S.T[h].toFixed(3)} s · θ = ${fm(th,1)}° · ${S.SL[h]?'절삭':'귀환'}<br>`+ch.df.s.map(s=>`${s.n}: ${fm(s.d[h],1)} ${ch.df.u}`).join('<br>');
  const tw=ch.tip.offsetWidth;ch.tip.style.left=(x+12+tw>W?x-12-tw:x+12)+'px';ch.tip.style.top=(ch.m.t+4)+'px'}
 else ch.tip.style.display='none';
}
CHS.forEach(ch=>{
 const idx=e=>{const r=ch.o.getBoundingClientRect(),x=e.clientX-r.left,t=(x-ch.m.l)/(ch.W-ch.m.l-ch.m.r)*S.T[S.n-1];return Math.max(0,Math.min(S.n-1,Math.round(t/S.dt)))};
 ch.o.addEventListener('mousemove',e=>{ch.hover=idx(e);dirty=true});
 ch.o.addEventListener('mouseleave',()=>{ch.hover=null;dirty=true});
 ch.o.addEventListener('click',e=>{tCur=S.T[idx(e)];playing=false;updPlay();dirty=true});
 ch.o.style.cursor='crosshair';
});

/* ---------- results ---------- */
function results(){
 const {t,m,k0}=K,v=S.v;
 $('kpi').innerHTML=[
  [fm(m.ratio,2)+' 배','시간비 (절삭 / 귀환)',''],
  [fm(m.Ts,3)+' s','절삭 행정 시간 · 크랭크 '+fm(t.slowDeg,1)+'°','slow'],
  [fm(m.Tf,3)+' s','귀환 행정 시간 · 크랭크 '+fm(t.fastDeg,1)+'°','fast'],
  [`<span style="color:var(--slow)">${fm(m.vslow,0)}</span> / <span style="color:var(--fast)">${fm(m.vfast,0)}</span>`,'최고 속도 절삭 / 귀환 (mm/s)',''],
  [fm(m.vr,2)+' 배','최고 속도비 (귀환 / 절삭)',''],
  [fm(m.stroke,1)+' mm','행정 길이',''],
  [fm(t.vB,1)+' mm/s','θ₀ = '+fm(v.th0,0)+'°에서 |v_B| ('+(k0.slow?'절삭':'귀환')+' 중)',k0.slow?'slow':'fast']
 ].map(([b,l,c])=>`<div><b class="${c}">${b}</b><small>${l}</small></div>`).join('');
 const err=(a,b)=>a==null||b==null||!isFinite(a)||!isFinite(b)?'—':Math.abs(a)<1e-9?fm(Math.abs(b),4):fm(Math.abs((b-a)/a)*100,4)+' %';
 const rows=[
  ['|v_B| at θ₀','mm/s',t.vB,m.vB],['ω_CB at θ₀','rad/s',t.wCB,m.wCB],['v_D at θ₀ (상대속도)','mm/s',t.vD,m.vD],['v_D at θ₀ (순간중심)','mm/s',t.vDic,m.vD],['a_D at θ₀','mm/s²',t.aD,m.aD],
  ['절삭 시간','s',t.Ts,m.Ts],['귀환 시간','s',t.Tf,m.Tf],['시간비','',t.ratio,m.ratio],['행정 길이','mm',t.stroke,m.stroke],['최고 속도비'+(Math.abs(v.h-v.L)<1e-9?'':' (근사)'),'',t.vr,m.vr]
 ];
 $('vt').innerHTML=`<thead><tr><th>항목</th><th>이론</th><th>시뮬레이션</th><th>오차</th></tr></thead><tbody>`+
  rows.map(r=>`<tr><td>${r[0]}</td><td class="n">${fm(r[2],4)} ${r[2]==null?'':r[1]}</td><td class="n">${fm(r[3],4)} ${r[3]==null?'':r[1]}</td><td class="n">${err(r[2],r[3])}</td></tr>`).join('')+'</tbody>';
}

/* ---------- controls ---------- */
function buildParams(){
 $('prms').innerHTML=PD.map(d=>{const [mn,mx,st,un]=d.rg;return `<div class="prm"><label for="n-${d.k}">${d.lab}${d.note?` <small>(${d.note})</small>`:''}</label><input type="range" id="r-${d.k}" min="${mn}" max="${mx}" step="${st}" value="${V[d.k]}" aria-label="${d.lab}"><span class="num"><input type="number" id="n-${d.k}" min="${mn}" max="${mx}" step="${st}" value="${V[d.k]}"><em>${un}</em></span></div>`}).join('');
 PD.forEach(d=>{const r=$('r-'+d.k),nb=$('n-'+d.k);
  const set=(val,src)=>{const [mn,mx]=d.rg;let x=parseFloat(val);if(!isFinite(x))return;x=Math.max(mn,Math.min(mx,x));
   const msg=bad({...V,[d.k]:x});const pn=$('pnote');
   if(msg){pn.textContent=msg;r.value=V[d.k];nb.value=V[d.k];return}
   V[d.k]=x;if(src!==r)r.value=x;if(src!==nb)nb.value=x;preset=-1;markPreset();pn.textContent='';rerun(false)};
  r.addEventListener('input',()=>set(r.value,r));nb.addEventListener('change',()=>set(nb.value,nb))});
}
function syncInputs(){PD.forEach(d=>{$('r-'+d.k).value=V[d.k];$('n-'+d.k).value=V[d.k]});$('dCCW').classList.toggle('on',V.dir>0);$('dCW').classList.toggle('on',V.dir<0)}
function markPreset(){[...$('presets').children].forEach((b,i)=>b.classList.toggle('on',i===preset))}
function loadPreset(i,play=true){preset=i;V={...BOOK,...PRE[i].v};syncInputs();markPreset();$('pnote').textContent='';rerun(true);if(play&&!reduce){playing=true;updPlay()}}
$('presets').innerHTML=PRE.map(p=>`<button type="button">${p.n}</button>`).join('');
[...$('presets').children].forEach((b,i)=>b.addEventListener('click',()=>loadPreset(i)));
const setDir=dr=>{V.dir=dr;syncInputs();preset=-1;markPreset();$('pnote').textContent='';rerun(false)};
$('dCCW').addEventListener('click',()=>setDir(1));$('dCW').addEventListener('click',()=>setDir(-1));

/* ---------- playback ---------- */
let playing=false,tCur=0,last=0,dirty=true;
const scrub=$('scrub');
function updPlay(){$('play').textContent=playing?'❚❚ 정지':'▶ 재생'}
$('play').addEventListener('click',()=>{if(!playing&&tCur>=S.T[S.n-1]-1e-9)tCur=0;playing=!playing;updPlay()});
$('rst').addEventListener('click',()=>{tCur=0;playing=false;updPlay();dirty=true});
scrub.addEventListener('input',()=>{tCur=+scrub.value;playing=false;updPlay();dirty=true});
document.addEventListener('keydown',e=>{if(e.code==='Space'&&!/INPUT|SELECT|BUTTON|TEXTAREA/.test(document.activeElement.tagName)){e.preventDefault();$('play').click()}});
function rerun(reset){simulate();const tm=S.T[S.n-1];scrub.max=tm;if(reset)tCur=0;else tCur=Math.min(tCur,tm);CHS.forEach((_,j)=>drawChart(j));results();dirty=true}
function frame(ts){
 const dt=last?Math.min(0.05,(ts-last)/1000):0;last=ts;
 if(playing){tCur+=dt*(+$('spd').value);const tm=S.T[S.n-1];if(tCur>=tm){tCur=tm;playing=false;updPlay()}dirty=true}
 if(dirty){const i=Math.min(S.n-1,Math.round(tCur/S.dt));drawStage(i);readouts(i);CHS.forEach((_,j)=>drawOverlay(j,i));scrub.value=tCur;$('tlab').textContent=`t = ${tCur.toFixed(3)} s`;dirty=false}
 requestAnimationFrame(frame);
}

/* ---------- init ---------- */
function redrawAll(){cols();fitStage();if(S)CHS.forEach((_,j)=>drawChart(j));dirty=true}
const ro1=new ResizeObserver(()=>fitStage());ro1.observe($('stagefig'));
const ro2=new ResizeObserver(()=>{if(S){CHS.forEach((_,j)=>drawChart(j));dirty=true}});CHS.forEach(ch=>ro2.observe(ch.fig));
new MutationObserver(redrawAll).observe(document.documentElement,{attributes:true,attributeFilter:['data-theme']});
matchMedia('(prefers-color-scheme: dark)').addEventListener('change',redrawAll);
if(document.fonts&&document.fonts.ready)document.fonts.ready.then(redrawAll);
cols();buildParams();loadPreset(0,false);fitStage();requestAnimationFrame(frame);
}
