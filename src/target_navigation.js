// Newton TaskLocationEnv HMD target placement + obstacle-aware walking target.
// Ported from mimickit/envs/task_location_env_vam.py. Physical robot/model
// and the Furniture TURN/APPROACH raw 4D observation override remain unchanged.
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1]];
const add=(a,b)=>[a[0]+b[0],a[1]+b[1]];
const mul=(a,s)=>[a[0]*s,a[1]*s];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const norm=a=>Math.hypot(a[0],a[1]);
const unit=a=>norm(a)>1e-8?mul(a,1/norm(a)):[1,0];
const bound=(n,a,b)=>Math.max(a,Math.min(b,n));
const nowSeconds=()=>performance.now()/1000;
const normalized=(x,y)=>unit([x,y]);
function convexHull(points){
 const sorted=points.map(p=>[p[0],p[1]]).sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
 const uniq=sorted.filter((p,i)=>!i||dist(p,sorted[i-1])>1e-9);
 if(uniq.length<3)return uniq;
 const lo=[],hi=[];
 for(const p of uniq){while(lo.length>1&&cross(sub(lo.at(-1),lo.at(-2)),sub(p,lo.at(-1)))<=1e-10)lo.pop();lo.push(p);}
 for(let k=uniq.length-1;k>=0;k--){const p=uniq[k];while(hi.length>1&&cross(sub(hi.at(-1),hi.at(-2)),sub(p,hi.at(-1)))<=1e-10)hi.pop();hi.push(p);}
 lo.pop();hi.pop();return lo.concat(hi);
}
function bbox(poly,margin=0){const xs=poly.map(p=>p[0]),ys=poly.map(p=>p[1]);return {low:[Math.min(...xs)-margin,Math.min(...ys)-margin],high:[Math.max(...xs)+margin,Math.max(...ys)+margin]};}
function inBBox(p,b){return p[0]>=b.low[0]&&p[0]<=b.high[0]&&p[1]>=b.low[1]&&p[1]<=b.high[1];}
function aabbOverlaps(low,high,box){return !(high[0]<box.low[0]||low[0]>box.high[0]||high[1]<box.low[1]||low[1]>box.high[1]);}
function segmentPointDistance2(a,b,p){const ab=sub(b,a);const t=bound(dot(sub(p,a),ab)/Math.max(dot(ab,ab),1e-12),0,1);const d=sub(p,add(a,mul(ab,t)));return dot(d,d);}
function pointPolygonMeasure(p,poly){
 let inside=true,min2=Infinity;
 for(let i=0;i<poly.length;i++){
  const a=poly[i],b=poly[(i+1)%poly.length];
  if(cross(sub(b,a),sub(p,a))< -1e-9)inside=false;
  min2=Math.min(min2,segmentPointDistance2(a,b,p));
 }
 return {inside,d2:min2};
}
function pointFree(p,obs,clearance){const m=pointPolygonMeasure(p,obs.poly);return !m.inside&&(clearance<=0||m.d2>=clearance*clearance-1e-10);}
function segmentsIntersect(a,b,c,d){
 const ab=sub(b,a),cd=sub(d,c),ca=sub(c,a),den=cross(ab,cd);
 if(Math.abs(den)<1e-12){
  if(Math.abs(cross(ab,ca))>1e-9)return false;
  const t0=dot(ca,ab)/Math.max(dot(ab,ab),1e-12),t1=dot(sub(d,a),ab)/Math.max(dot(ab,ab),1e-12);
  return Math.max(t0,t1)>=-1e-9&&Math.min(t0,t1)<=1+1e-9;
 }
 const t=cross(ca,cd)/den,u=cross(ca,ab)/den;
 return t>=-1e-9&&t<=1+1e-9&&u>=-1e-9&&u<=1+1e-9;
}
function segmentFree(a,b,obs,clearance=.20){
 const low=[Math.min(a[0],b[0]),Math.min(a[1],b[1])],high=[Math.max(a[0],b[0]),Math.max(a[1],b[1])];
 for(const o of obs){
  if(!aabbOverlaps(low,high,o))continue;
  if(!pointFree(a,o,clearance)||!pointFree(b,o,clearance))return false;
  for(let i=0;i<o.poly.length;i++){
   const c=o.poly[i],d=o.poly[(i+1)%o.poly.length];
   if(segmentsIntersect(a,b,c,d))return false;
   if(clearance>0){
    const c2=clearance*clearance;
    if(segmentPointDistance2(a,b,c)<c2-1e-10||segmentPointDistance2(a,b,d)<c2-1e-10||
       segmentPointDistance2(c,d,a)<c2-1e-10||segmentPointDistance2(c,d,b)<c2-1e-10)return false;
   }
  }
 }
 return true;
}
function allFree(p,obs,clearance){return obs.every(o=>!inBBox(p,o)||pointFree(p,o,clearance));}
function playerFree(p,player,radius){return !player||dist(p,player)>=radius-1e-8;}
function offsetCorners(poly,clearance,extra){
 const out=[];
 for(let i=0;i<poly.length;i++){
  const prev=unit(sub(poly[i],poly[(i+poly.length-1)%poly.length]));
  const next=unit(sub(poly[(i+1)%poly.length],poly[i]));
  const nPrev=[prev[1],-prev[0]],nNext=[next[1],-next[0]];
  const bis=unit(add(nPrev,nNext));const length=(clearance+extra)/Math.max(.15,dot(bis,nPrev));
  out.push(add(poly[i],mul(bis,length)));
 }
 return out;
}

export class HMDTargetController{
 constructor(){this.stationaryDistance=.50;this.movingDistance=.50;this.yawDeadzone=10*Math.PI/180;
  this.speedOn=.35;this.speedOff=.20;this.smoothing=.12;this.reset();}
 reset(){this.prev=null;this.placementFacing=null;this.filteredSpeed=0;this.moving=false;this.lastAt=0;}
 update(player,hmdQuat,root,frozen=false,dt=1/30){
  if(frozen||!player||!hmdQuat){this.reset();return null;}
  // Same raw quaternion XY yaw projection as Newton TaskLocationEnv.
  const facing=normalized(1-2*hmdQuat[2]*hmdQuat[2],2*hmdQuat[3]*hmdQuat[2]);
  if(!this.placementFacing)this.placementFacing=facing.slice();
  else {const prev=this.placementFacing;
   const delta=Math.atan2(cross(prev,facing),dot(prev,facing));
   const step=Math.sign(delta)*Math.max(0,Math.abs(delta)-this.yawDeadzone);
   const c=Math.cos(step),s=Math.sin(step);
   this.placementFacing=[c*prev[0]-s*prev[1],s*prev[0]+c*prev[1]];}
  const speed=this.prev?dist(player,this.prev)/Math.max(dt,1e-6):0;
  const alpha=dt/(this.smoothing+dt);this.filteredSpeed+=alpha*(speed-this.filteredSpeed);
  this.moving=this.prev!==null&&(this.moving?this.filteredSpeed>this.speedOff:this.filteredSpeed>=this.speedOn);
  this.prev=player.slice(0,2);
  const dir=this.moving?normalized(root[0]-player[0],root[1]-player[1]):this.placementFacing;
  return [player[0]+dir[0]*(this.moving?this.movingDistance:this.stationaryDistance),
          player[1]+dir[1]*(this.moving?this.movingDistance:this.stationaryDistance)];
 }
}

export class SafeTargetPlanner{
 constructor(scene){
  this.scene=scene;
  // Exact Newton amp_g1_vam_env.yaml overrides; remaining values match
  // TaskLocationEnv defaults unless the inference YAML overrides them.
  this.radius=1.20;this.directRadius=2.00;this.grid=.10;this.clearance=.20;
  this.playerRadius=.50;this.heightBelow=.80;this.heightAbove=.70;
  this.escapeSpacing=.05;this.rescueStall=1.5;this.moveThreshold=.12;
  this.goalChange=.35;this.rescueMinGoal=.55;this.routeInterval=.35;
  this.routeCornerExtra=.06;this.rescueLookaheadMin=.60;this.rescueAlignment=.55;
  this.wideMinHalfspan=.85;this.wideMinLateral=.55;
  this.smoothTau=.25;this.smoothSpeed=1.0;this.rescueMinReach=.45;
  // Near furniture, avoid a zero-distance Walking waypoint. A short move
  // strictly away from the nearest collider is allowed even while the root
  // is still inside the CLEARANCE shell (never inside the solid footprint).
  this.nearEscapeStep=.40;this.nearEscapeMargin=.15;this.nearEscapeTrigger=.22;
  this.offsets=[];for(let y=-this.radius;y<=this.radius+1e-8;y+=this.grid)
   for(let x=-this.radius;x<=this.radius+1e-8;x+=this.grid)
    if(x*x+y*y<=this.radius*this.radius+1e-8)this.offsets.push([x,y]);
  this.safe=[0,0];this.mode='DIRECT';this.obstacleCount=0;
  this.reset();
 }
 reset(){this.rescue=null;this.routeCache=null;this.routeSide=0;this.wideHeading=null;this.lastStamp=null;this.hasSafe=false;this.prevFrozen=null;this.lastMode='';this.cachedObstacles=[];this.cacheAt=-Infinity;}
 modeSet(value){this.mode=value;
  if(value!==this.lastMode){if(['RESCUE WALL','RESCUE CORNER','CLEARANCE ESCAPE','ROOT FALLBACK'].includes(value))
   console.info(`[SafeTarget] ${value}`);this.lastMode=value;}
 }
 // The furniture collider is the original registered compound OBB, not its
 // heightmap occupancy grid. Match Newton's 2D convex-hull projection and
 // vertical root band filtering before checking any path.
 collect(now){
  if(now-this.cacheAt<.10)return this.cachedObstacles;
  const obs=[];
  if(this.scene){
   for(const id of this.scene.active.keys()){
    // Navigation must include tilted furniture too. FurnitureScene.get()
    // filters tilted assets for *policy* target generation, whereas Newton's
    // collision avoidance uses all registered environment boxes.
    const pose=this.scene.active.get(id),asset=this.scene.assets?.get(id);
    if(!pose||!asset)continue;
    const f={asset,q:pose.quat,pose:{pos:[pose.pos[0],pose.pos[1],pose.pos[2]+(this.scene.offsetZ??0)]}};
    for(const g of f.asset.geoms){
     const signs=[-1,1],vertices=[];
     for(const sx of signs)for(const sy of signs)for(const sz of signs){
      const v=[sx*g.half[0],sy*g.half[1],sz*g.half[2]];
      // Geometry quaternion -> furniture quaternion, both xyzw.
      const v1=rotateQuat(g.quat,v),v2=rotateQuat(f.q,add3(g.pos,v1));
      vertices.push([v2[0]+f.pose.pos[0],v2[1]+f.pose.pos[1],v2[2]+f.pose.pos[2]]);
     }
     const poly=convexHull(vertices);if(poly.length<3)continue;
     const bb=bbox(poly,this.clearance);
     obs.push({...bb,poly,bottom:Math.min(...vertices.map(v=>v[2])),top:Math.max(...vertices.map(v=>v[2])),id});
    }
   }
  }
  this.cachedObstacles=obs;this.cacheAt=now;return obs;
 }
 // Newton's physical-HMD rear half-circle. Disabled when the basic target is
 // frozen; it uses raw HMD yaw and the shared furniture clearance.
 hmdRear(player,hmdQuat){
  if(!player||!hmdQuat)return null;
  const [z,w]=[hmdQuat[2],hmdQuat[3]],heading=unit([1-2*z*z,2*w*z]);
  const r=Math.max(.001,.40-this.clearance)/Math.cos(Math.PI/20);
  const poly=[player.slice(0,2)];
  for(let i=0;i<=10;i++){
   const a=Math.PI/2+i*Math.PI/10;
   const xy=[Math.cos(a)*r,Math.sin(a)*r];
   poly.push([player[0]+heading[0]*xy[0]-heading[1]*xy[1],player[1]+heading[1]*xy[0]+heading[0]*xy[1]]);
  }
  const hull=convexHull(poly);return {...bbox(hull,this.clearance),poly:hull,bottom:-Infinity,top:Infinity,id:'HMD'};
 }
 // Newton _hmd_adjust_basic_target: WHITE target should not be placed
 // inside furniture either. Forward ray contracts from the nominal 0.5m to
 // the configured .2m minimum; if blocked, search the 1.5m HMD annulus by
 // minimal angular deviation, then proximity to the nominal point.
 adjustBasicTarget(player,root,nominal,facing,hmdQuat,moving=false,now=nowSeconds()){
  if(!player||!facing)return nominal;
  const center=player.slice(0,2),dir=unit(facing),goal=nominal.slice(0,2);
  const relevant=this.collect(now).filter(o=>
   o.top>=root[2]-this.heightBelow&&o.bottom<=root[2]+this.heightAbove);
  const hmd=this.hmdRear(center,hmdQuat);if(hmd)relevant.push(hmd);
  if(!relevant.length||allFree(goal,relevant,this.clearance))return goal;
  const minDistance=.20,radius=1.50,step=.025;
  if(!moving){
   const distance=Math.max(dist(goal,center),minDistance);
   const n=Math.max(2,Math.ceil((distance-minDistance)/step)+1);
   for(let i=0;i<n;i++){
    const r=distance-(distance-minDistance)*i/(n-1);
    const candidate=add(center,mul(dir,r));
    if(allFree(candidate,relevant,this.clearance))return candidate;
   }
  }
  // Angle is the primary key, distance-to-nominal the secondary key.
  const n=Math.max(2,Math.ceil((radius-minDistance)/step)+1);
  for(let degrees=0;degrees<=180;degrees+=5){
   const angles=degrees===0?[0]:[-degrees*Math.PI/180,degrees*Math.PI/180];
   let best=null,score=Infinity;
   for(const angle of angles){
    const ca=Math.cos(angle),sa=Math.sin(angle),u=[ca*dir[0]-sa*dir[1],sa*dir[0]+ca*dir[1]];
    for(let i=0;i<n;i++){
     const r=minDistance+(radius-minDistance)*i/(n-1),p=add(center,mul(u,r));
     const dd=dist(p,goal);
     if(dd>=score||!allFree(p,relevant,this.clearance))continue;
     best=p;score=dd;
    }
   }
   if(best)return best;
  }
  if(!this.warnedNoWhite){console.warn('[HMD-TAR] no free white basic target within 1.5m');this.warnedNoWhite=true;}
  return goal; // Newton retains the nominal basic target on total failure.
 }
 // Strict, one-way escape from a *clearance shell*, not through collision.
 // Use only if normal LOS rejects the root, exactly as Newton does.
 clearanceEscape(start,end,obs){
  const length=dist(start,end);if(length<.10||!Number.isFinite(length))return false;
  const n=Math.min(65,Math.max(3,Math.ceil(length/this.escapeSpacing)+1));
  for(const o of obs){
   const low=[Math.min(start[0],end[0]),Math.min(start[1],end[1])];
   const high=[Math.max(start[0],end[0]),Math.max(start[1],end[1])];
   if(!aabbOverlaps(low,high,o))continue;
   let beganNear=false,escaped=false,previousDistance=0;
   for(let i=0;i<n;i++){
    const p=add(start,mul(sub(end,start),i/(n-1)));
    const m=pointPolygonMeasure(p,o.poly);
    if(m.inside)return false; // never traverse solid geometry
    const near=m.d2<this.clearance*this.clearance-1e-10;
    if(i===0){beganNear=near;previousDistance=m.d2;continue;}
    if(!beganNear&&near)return false;
    if(beganNear){
     if(!escaped){
      if(m.d2<previousDistance-1e-8)return false;
      if(!near)escaped=true;
     }else if(near)return false;
    }
    previousDistance=m.d2;
   }
   if(beganNear&&!escaped)return false;
  }
  return true;
 }
 // Check a *short, partial* escape inside the clearance shell. Unlike
 // clearanceEscape(), the .20m waypoint need not reach full clearance yet;
 // every sampled point must remain outside solids and increase (or preserve)
 // its distance from every collider whose clearance is already violated.
 shortOutwardValid(start,end,obs,player){
  if(player&&dist(start,player)>=this.playerRadius-1e-6&&
      !playerFree(end,player,this.playerRadius))return false;
  if(player&&dist(start,player)<this.playerRadius-1e-6&&
      dist(end,player)<dist(start,player)-1e-5)return false;
  for(const o of obs){
   const low=[Math.min(start[0],end[0]),Math.min(start[1],end[1])];
   const high=[Math.max(start[0],end[0]),Math.max(start[1],end[1])];
   if(!aabbOverlaps(low,high,o))continue;
   const atStart=pointPolygonMeasure(start,o.poly);
   if(atStart.inside)return false;
   const beganNear=atStart.d2<this.clearance*this.clearance-1e-10;
   let before=atStart.d2;
   for(let j=1;j<=8;j++){
    const p=add(start,mul(sub(end,start),j/8));
    const m=pointPolygonMeasure(p,o.poly);
    if(m.inside)return false;
    const near=m.d2<this.clearance*this.clearance-1e-10;
    if(beganNear){
     if(m.d2<before-1e-8)return false;
    }else if(near)return false;
    before=m.d2;
   }
  }
  return true;
 }
 nearFurnitureEscape(center,obs,player){
  // This is intentionally limited to real furniture, not the HMD rear zone.
  // Starting INSIDE solid furniture stays with the existing safe fallback.
  const sources=[];
  for(const o of obs){
   if(o.id==='HMD')continue;
   const m=pointPolygonMeasure(center,o.poly);
   if(m.inside)return null;
   const d=Math.sqrt(m.d2);
   if(d>this.clearance+this.nearEscapeMargin)continue;
   let closest=null,best=Infinity;
   for(let i=0;i<o.poly.length;i++){
    const a=o.poly[i],b=o.poly[(i+1)%o.poly.length],ab=sub(b,a);
    const t=bound(dot(sub(center,a),ab)/Math.max(1e-12,dot(ab,ab)),0,1);
    const p=add(a,mul(ab,t)),d2=dot(sub(center,p),sub(center,p));
    if(d2<best){best=d2;closest=p;}
   }
   if(closest){const v=sub(center,closest);
    sources.push({distance:d,dir:norm(v)>1e-7?unit(v):unit(sub(center,centroid(o.poly)))});}
  }
  if(!sources.length)return null;
  sources.sort((a,b)=>a.distance-b.distance);
  const base=sources[0].dir;
  // Favour the nearest exterior normal, then try sides if other furniture
  // blocks the escape direction.  No winding through an actual footprint.
  for(const deg of [0,15,-15,30,-30,45,-45,60,-60,90,-90,120,-120,180]){
   const ang=deg*Math.PI/180,c=Math.cos(ang),s=Math.sin(ang);
   const dir=[c*base[0]-s*base[1],s*base[0]+c*base[1]];
   const point=add(center,mul(dir,this.nearEscapeStep));
   if(this.shortOutwardValid(center,point,obs,player))return point;
  }
  return null;
 }
 rescueReset(){this.rescue=null;this.routeCache=null;this.routeSide=0;this.wideHeading=null;}
 freeCandidates(start,obs,player){
  const pts=[];
  for(const offset of this.offsets){
   const p=add(start,offset);
   if(playerFree(p,player,this.playerRadius)&&allFree(p,obs,this.clearance))pts.push(p);
  }
  return pts;
 }
 lookahead(center,want,player,obs,initialDirection,side){
  const dir=sub(initialDirection,center),len=norm(dir);if(len<1e-6)return null;
  const u=mul(dir,1/len),desired=sub(want,center),minimum=Math.min(this.rescueLookaheadMin,this.radius*.95);
  let best=null,bestScore=-Infinity;
  for(const v of this.offsets){
   const radial=norm(v);if(radial<minimum||radial>this.radius+1e-7)continue;
   const progress=dot(v,u);if(progress/Math.max(radial,1e-9)<this.rescueAlignment)continue;
   if(side&&norm(desired)>1e-6&&cross(desired,v)*side< -1e-5)continue;
   const p=add(center,v);
   if(!playerFree(p,player,this.playerRadius)||!allFree(p,obs,this.clearance)||
      !segmentFree(center,p,obs,this.clearance))continue;
   const score=progress+.35*radial-.35*(radial-progress);
   if(score>bestScore){bestScore=score;best=p;}
  }
  return best;
 }
 wideWall(center,want,player,obs){
  const d=sub(want,center),len=norm(d);if(len<1e-6)return null;
  const forward=mul(d,1/len),left=[-forward[1],forward[0]];
  const blockers=obs.filter(o=>!segmentFree(center,want,[o],this.clearance));
  blockers.sort((a,b)=>dist(centroid(a.poly),center)-dist(centroid(b.poly),center));
  if(!blockers.length)return null;
  const projections=blockers[0].poly.map(p=>dot(sub(p,center),left));
  const le=Math.max(...projections),re=-Math.min(...projections);
  let heading,side;
  if(!this.wideHeading){
   if(Math.min(le,re)<this.wideMinHalfspan)return null;
   side=le<=re?1:-1;heading=mul(left,side);this.wideHeading={heading,side};
  }else {({heading,side}=this.wideHeading);
   if((side>0?le:re)<this.wideMinHalfspan){this.wideHeading=null;return null;}}
  let best=null,bestScore=-Infinity;
  for(const off of this.offsets){
   const along=dot(off,heading);if(along<this.wideMinLateral)continue;
   const p=add(center,off);if(!playerFree(p,player,this.playerRadius)||
      !allFree(p,obs,this.clearance)||!segmentFree(center,p,obs,this.clearance))continue;
   const progress=dot(off,forward),score=along+.12*progress-.25*Math.abs(progress);
   if(score>bestScore){bestScore=score;best=p;}
  }
  return best?{point:best,side,mode:'RESCUE WALL'}:null;
 }
 cornerRoute(center,want,player,obs){
  const direction=sub(want,center),length=norm(direction);if(length<1e-5)return null;
  const blockers=obs.filter(o=>!segmentFree(center,want,[o],this.clearance));
  blockers.sort((a,b)=>dist(centroid(a.poly),center)-dist(centroid(b.poly),center));
  const corners=[];for(const o of blockers.slice(0,2))corners.push(...offsetCorners(o.poly,this.clearance,this.routeCornerExtra));
  const validCorners=corners.slice(0,12).filter(p=>allFree(p,obs,this.clearance));
  if(!validCorners.length)return null;
  const clipped=add(center,mul(direction,Math.min(1,this.radius/length)));
  const sortedPts=this.offsets.map(v=>add(center,v)).sort((a,b)=>dist(a,want)-dist(b,want));
  const goals=[];
  for(const p of [clipped,...sortedPts.slice(0,120)]){
   if(!playerFree(p,player,this.playerRadius)||!allFree(p,obs,this.clearance))continue;
   if(goals.some(x=>dist(x,p)<this.grid*.8))continue;
   goals.push(p);if(goals.length>=6)break;
  }
  if(!goals.length)return null;
  const nodes=[center,...validCorners,...goals],goalStart=1+validCorners.length;
  const adjacency=nodes.map(()=>[]);
  for(let i=0;i<goalStart;i++)for(let j=i+1;j<nodes.length;j++){
   if(segmentFree(nodes[i],nodes[j],obs,this.clearance)){
    const d=dist(nodes[i],nodes[j]);adjacency[i].push([j,d]);adjacency[j].push([i,d]);
   }
  }
  const queue=[{cost:0,node:0,side:0,path:[0]}],seen=new Map(),routes=[];
  let iterations=0;
  while(queue.length&&iterations++<5000){
   queue.sort((a,b)=>a.cost-b.cost);const cur=queue.shift();
   if(cur.cost>(seen.get(`${cur.node}:${cur.side}`)??Infinity)+1e-8)continue;
   if(cur.node>=goalStart){routes.push({...cur,score:cur.cost+2.5*dist(nodes[cur.node],want)});continue;}
   for(const [next,d] of adjacency[cur.node]){
    if(cur.node!==0&&next===0||cur.path.includes(next))continue;
    const s=cur.node===0?Math.sign(cross(direction,sub(nodes[next],center))):cur.side;
    const cost=cur.cost+d,key=`${next}:${s}`;
    if(cost>=(seen.get(key)??Infinity))continue;
    seen.set(key,cost);queue.push({cost,node:next,side:s,path:[...cur.path,next]});
   }
  }
  routes.sort((a,b)=>((this.routeSide!==0&&a.side!==this.routeSide)?1:0)-
    ((this.routeSide!==0&&b.side!==this.routeSide)?1:0)||a.score-b.score);
  for(const route of routes){
   let chosen=null;
   for(const idx of route.path.slice(1)){
    const d=sub(nodes[idx],center),length=norm(d);if(length<1e-8)continue;
    const p=add(center,mul(d,Math.min(1,this.radius/length)));
    if(!segmentFree(center,p,obs,this.clearance))break;
    if(!playerFree(p,player,this.playerRadius))continue;
    chosen=p;
    if(length<this.radius){const extended=add(center,mul(d,this.radius/length));
     if(playerFree(extended,player,this.playerRadius)&&segmentFree(center,extended,obs,this.clearance)){
      chosen=extended;break;}}
    if(length>=this.radius)break;
   }
   if(chosen){
    const advanced=this.lookahead(center,want,player,obs,nodes[route.path[1]],route.side);
    return {point:advanced??chosen,side:route.side,mode:'RESCUE CORNER'};
   }
  }
  return null;
 }
 rescueTry(center,want,player,obs,now,fullPathObs=obs){
  // An active rescue must not be cancelled simply because the local 2m
  // lookahead is clear.  Test visibility to the FULL desired target and
  // preserve the route while a more distant collider still blocks it.
  if(dist(want,center)<this.rescueMinGoal||
      (segmentFree(center,want,fullPathObs,this.clearance)&&
       allFree(want,fullPathObs,this.clearance))){this.rescueReset();return null;}
  // With no nearby obstacle a previously active rescue may keep tracking
  // its waypoint, but no new stalled rescue is initiated in empty space.
  if(!obs.length&&!this.rescue?.active){this.rescueReset();return null;}
  if(!this.rescue){this.rescue={at:now,root:center.slice(),want:want.slice(),active:false};return null;}
  const r=this.rescue;
  if(!r.active&&dist(r.want,want)>=this.goalChange||!r.active&&dist(r.root,center)>=this.moveThreshold){
   this.rescue={at:now,root:center.slice(),want:want.slice(),active:false};return null;
  }
  if(!r.active&&now-r.at<this.rescueStall)return null;
  r.active=true;
  const cached=this.routeCache;
  const cachedValid=!!(cached?.point&&dist(cached.point,center)>.30&&
      dist(cached.point,center)<=this.radius+1e-6&&
      playerFree(cached.point,player,this.playerRadius)&&
      allFree(cached.point,fullPathObs,this.clearance)&&
      segmentFree(center,cached.point,obs,this.clearance));
  if(cached){
   if(!cached.point&&now-cached.at<this.routeInterval)return null;
   if(cachedValid&&now-cached.at<this.routeInterval&&
      dist(cached.root,center)<.15&&dist(cached.want,want)<.18)
    return {point:cached.point,mode:cached.mode};
  }
  const selection=obs.length?(this.wideWall(center,want,player,obs)??
      this.cornerRoute(center,want,player,obs)):null;
  if(!selection){
   // Replanning occasionally fails at the edge of a wall/corner.  Do not
   // replace a still-reachable rescue waypoint with a near-foot GRID target.
   if(cachedValid)return {point:cached.point,mode:cached.mode};
   this.routeCache={at:now,root:center.slice(),want:want.slice(),point:null};
   return null;
  }
  if(selection.side)this.routeSide=selection.side;
  this.routeCache={at:now,root:center.slice(),want:want.slice(),point:selection.point,mode:selection.mode};
  return selection;
 }
 smooth(prev,raw,center,player,obs,avoidance,limit,now){
  if(!this.hasSafe||this.lastStamp===null){this.lastStamp=now;this.hasSafe=true;return raw;}
  const dt=bound(now-this.lastStamp,.001,.15);this.lastStamp=now;
  const delta=sub(raw,prev),length=norm(delta);if(length<=1e-6)return raw;
  const alpha=this.smoothTau<=0?1:1-Math.exp(-dt/this.smoothTau);
  let p=add(prev,mul(delta,Math.min(length*alpha,this.smoothSpeed*dt)/length));
  if(this.rescue?.active&&dist(raw,center)>=this.rescueMinReach&&dist(p,center)<this.rescueMinReach)p=raw;
  const radial=dist(p,center);if(radial>limit)p=add(center,mul(sub(p,center),limit/radial));
  if(avoidance&&!playerFree(p,player,this.playerRadius))return raw;
  if(!allFree(p,obs,this.clearance)||!segmentFree(center,p,obs,this.clearance)){
   // Clearance-shell escape interpolation is valid only if it maintains the
   // same monotonically outward ray. If not, use the validated raw waypoint.
   if(!this.clearanceEscape(center,p,obs))return raw;
  }
  return p;
 }
 resolve(root,want,player=null,unfrozen=true,hmdQuat=null,now=nowSeconds()){
  const center=root.slice(0,2),goal=want.slice(0,2),physicalPlayer=player?.slice(0,2)??null;
  if(this.prevFrozen===null)this.prevFrozen=!unfrozen;
  if(this.prevFrozen!==!unfrozen){this.rescueReset();this.hasSafe=false;this.lastStamp=null;this.prevFrozen=!unfrozen;}
  const old=this.safe.slice();const diff=sub(goal,center),length=norm(diff);
  const clipped=add(center,mul(diff,Math.min(1,this.radius/Math.max(length,1e-12))));
  const direct=add(center,mul(diff,Math.min(1,this.directRadius/Math.max(length,1e-12))));
  const all=this.collect(now);
  const relevant=[],directRelevant=[],heightRelevant=[];
  for(const o of all){
   if(o.top<root[2]-this.heightBelow||o.bottom>root[2]+this.heightAbove)continue;
   heightRelevant.push(o);
   const ne=Math.hypot(Math.max(o.low[0]-center[0],0,center[0]-o.high[0]),
       Math.max(o.low[1]-center[1],0,center[1]-o.high[1]));
   if(ne<=this.directRadius)directRelevant.push(o);
   if(ne<=this.radius)relevant.push(o);
  }
  // HMD rear zone affects the safe target only when tracking is live.
  if(unfrozen&&physicalPlayer&&hmdQuat){
   const hmd=this.hmdRear(physicalPlayer,hmdQuat);
   if(hmd){const near=Math.hypot(Math.max(hmd.low[0]-center[0],0,center[0]-hmd.high[0]),
           Math.max(hmd.low[1]-center[1],0,center[1]-hmd.high[1]));
    heightRelevant.push(hmd);
    if(near<=this.directRadius)directRelevant.push(hmd);
    if(near<=this.radius)relevant.push(hmd);}
  }
  this.obstacleCount=relevant.length;
  this.latestRelevant=relevant;
  let raw=clipped,context=relevant,avoidance=false,limit=this.radius,mode='DIRECT';
  // Give an actually clear, full straight path priority over any cached
  // corner/wall route. This also prevents stale Rescue state making the agent
  // detour when the furniture or user target has moved out of the path.
  const fullDirectClear=allFree(goal,heightRelevant,this.clearance)&&
      segmentFree(center,goal,heightRelevant,this.clearance);
  const rescuedBefore=!!this.rescue?.active;
  // A clear LOCAL segment may occur halfway through an active detour while
  // the full goal is still hidden behind furniture.  Do not reset Rescue in
  // that case: run the same stateful router below.
  if(segmentFree(center,direct,directRelevant,this.clearance)&&
      (fullDirectClear||!this.rescue?.active)){
   raw=direct;context=directRelevant;limit=this.directRadius;this.rescueReset();
  }else{
   avoidance=true;
   if(segmentFree(center,clipped,relevant,this.clearance)){
    raw=clipped;mode='NEAR DIRECT';
   }else{
    let best=null,bestDist=Infinity;
    const candidates=this.freeCandidates(center,relevant,physicalPlayer);
    for(const p of candidates){
     const score=dist(p,goal);
     if(score>=bestDist)continue;
     if(segmentFree(center,p,relevant,this.clearance)){best=p;bestDist=score;}
    }
    if(best){raw=best;mode='GRID';
     if(length>.35&&dist(raw,center)<.20&&playerFree(clipped,physicalPlayer,this.playerRadius)&&
         this.clearanceEscape(center,clipped,relevant)){
      raw=clipped;mode='CLEARANCE ESCAPE';}
    }else if(length>=.10&&playerFree(clipped,physicalPlayer,this.playerRadius)&&
              this.clearanceEscape(center,clipped,relevant)){
     raw=clipped;mode='CLEARANCE ESCAPE';
    }else{
     // Previous validated safe target can still be useful when no grid
     // waypoint is reachable. Otherwise choose root; never invent a path.
     if(dist(old,center)<=this.radius&&segmentFree(center,old,relevant,this.clearance)&&
        playerFree(old,physicalPlayer,this.playerRadius)){
      raw=old;mode='PREVIOUS';
     }else{raw=center;mode='ROOT FALLBACK';}
    }
   }
   // Newton rescue runs even if the clipped local target is free, provided
   // the FULL desired goal remains blocked and the robot has stalled.
   const rescue=this.rescueTry(center,goal,physicalPlayer,relevant,now,
       this.rescue?.active?heightRelevant:relevant);
   if(rescue){raw=rescue.point;mode=rescue.mode;}
   else if(!this.rescue?.active&&
       segmentFree(center,direct,directRelevant,this.clearance)){
    // Rescue has genuinely finished: restore the longer 2m direct target.
    raw=direct;context=directRelevant;limit=this.directRadius;avoidance=false;mode='DIRECT';
   }
  }
  // If all reachable regular targets are under ~20cm from the root while it
  // is beside furniture, guide the Walking actor ~20cm OUT of the clearance
  // shell instead of commanding a zero-distance point at its feet.
  // This is NOT a Furniture-policy switch or a path through furniture.
  if(length>.35&&['ROOT FALLBACK','GRID','PREVIOUS'].includes(mode)&&
      dist(raw,center)<this.nearEscapeTrigger){
   const nudge=this.nearFurnitureEscape(center,relevant,physicalPlayer);
   if(nudge){raw=nudge;mode='NEAR ESCAPE';context=relevant;avoidance=true;}
  }
  // Newton's output smoothing does not invalidate a clearance escape. Check
  // the full path again; otherwise prefer the just-validated raw waypoint.
  const rawEscape=mode==='CLEARANCE ESCAPE'||mode==='NEAR ESCAPE';
  // A stale lateral waypoint can keep the green marker curving even after
  // the true straight path opens. Do not carry Rescue smoothing across the
  // explicit full-LOS recovery: the new direct waypoint is already validated.
  const directRecovered=rescuedBefore&&fullDirectClear&&mode==='DIRECT';
  let result;
  if(rawEscape||directRecovered){this.lastStamp=now;this.hasSafe=true;result=raw;}
  else result=this.smooth(old,raw,center,physicalPlayer,context,avoidance,limit,now);
  this.safe=result;this.modeSet(mode);return result;
 }
 // Diagnostic/compatibility helper: use the same polygons as the last
 // policy target resolution (not an independent collision approximation).
 routeFree(from,to){return segmentFree(from,to,this.latestRelevant??[],this.clearance);}
}
function add3(a,b){return [a[0]+b[0],a[1]+b[1],a[2]+b[2]];}
function rotateQuat(q,v){
 const uv=[q[1]*v[2]-q[2]*v[1],q[2]*v[0]-q[0]*v[2],q[0]*v[1]-q[1]*v[0]];
 const uuv=[q[1]*uv[2]-q[2]*uv[1],q[2]*uv[0]-q[0]*uv[2],q[0]*uv[1]-q[1]*uv[0]];
 return [v[0]+2*(q[3]*uv[0]+uuv[0]),v[1]+2*(q[3]*uv[1]+uuv[1]),v[2]+2*(q[3]*uv[2]+uuv[2])];
}
function centroid(poly){return poly.reduce((v,p)=>add(v,p),[0,0]).map(x=>x/poly.length);}
