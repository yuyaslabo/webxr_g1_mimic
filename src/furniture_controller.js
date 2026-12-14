// Browser controller for pre-registered compound furniture. Mirrors the
// Newton turn -> backward approach -> furniture -> exit phase structure.
// Exact Newton's large obstacle/rescue planner and dense target pool are not
// reproduced here; those require a separate parity verification.
import {headingLocal,quatRotate,quatConj} from './web_runtime.js';
const norm2=v=>{const l=Math.hypot(v[0],v[1]);return l>1e-8?[v[0]/l,v[1]/l]:[1,0];};
const d2=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const inHeading=(v,h)=>{const c=Math.cos(h),s=Math.sin(h);return [c*v[0]+s*v[1],-s*v[0]+c*v[1]];};
export class FurnitureController{
 constructor(scene){
  this.scene=scene;this.stage='idle';this.id=null;this.locked=null;this.pair=null;this.exitPair=null;
  this.enterOrigin=null;this.cooldown=new Map();this.walkingOverride=null;
  this.manualTarget=null;this.manualFacing=null;
  this.near=.90;this.basicGate=.30;this.switchDistance=.45;this.approachDistance=.10;
  this.turnAngleDeg=40;this.targetClearance=.08;this.headDistance=.45;
  this.minElev=60;this.maxElev=85;this.exitDistance=.60;this.exitClearance=.15;this.exitHighStep=.15;
  // Offline demo only: permit randomized initial furniture head targets from
  // 0 to 90 degrees. Null retains the normal 60/72.5/85 degree candidates.
  this.demoHeadAngleRange=null;this.demoRandom=Math.random;
  // Each stalled ordinary exit extends the root/head retreat waypoint by
  // 1.0m of travel, NOT a 1.0m exclusion shell around furniture colliders.
  this.exitStallTime=1.0;this.exitExtraDistance=1.0;this.stallTime=1.0;
  // Smooth only the extra retreat distance applied by an ordinary exit STALL.
  // The original exit target is still selected immediately; each +1.0m
  // extension then moves both root/head targets with an eased transition.
  this.exitTargetTransitionSeconds=.8;this._exitTargetMotion=null;
  // Newton furniture_stall_retry_*; shorten the Web-only retry exit to avoid excessive travel.
  this.stallZMotion=.03;this.stallRootMotion=.03;
  // A stall retry starts OUTSIDE the furniture footprint. Do not require
  // reaching the distant generic exit waypoint: release Furniture as soon
  // as the root makes this much outward progress while safely clear.
  this.stallRetryEscapeStep=.20;
  this._stallRetryKey=null;this._stallExit=false;this._stallExitStart=null;this._stallExitDir=null;
  this._exitWindow=null;this._activeWindow=null;this._refreshAt=0;this.lastRoot=null;this.lastHeading=0;
  this.approachInfo={phase:'idle',atom:null,basicDistance:null,nearestDistance:null,turnErrorDeg:null,
    active:false,localPosition:null,localFacing:null,worldTarget:null,worldFacing:null};
 }
 reset(){this.stage='idle';this.id=null;this.pair=null;this.exitPair=null;this.locked=null;this.manualTarget=null;this.manualFacing=null;this.walkingOverride=null;this._exitWindow=null;this._exitTargetMotion=null;this._activeWindow=null;this._stallRetryKey=null;this._stallExit=false;this._stallExitStart=null;this._stallExitDir=null;this.approachInfo={phase:'idle',atom:null,basicDistance:null,nearestDistance:null,turnErrorDeg:null,active:false,localPosition:null,localFacing:null,worldTarget:null,worldFacing:null};}
 get active(){return this.stage==='active'||this.stage==='exit';}
 status(){
  if(this.stage==='exit'&&this.locked!==null&&this.locked!==this.id)
   return `${this.id} (EXIT -> ${this.locked} ENTRY LOCK)`;
  return this.id==null?(this.locked!=null?`${this.locked} (ENTRY LOCK / ${this.stage})`:'none'):`${this.id} (${this.stage})`;
 }
 enter(id){
  if(!this.scene.get(id))return false;
  // A new explicit selection supersedes an automatic stall retry.
  this._stallRetryKey=null;this._stallExit=false;this._stallExitStart=null;this._stallExitDir=null;
  this.locked=id;
  if(this.active){
   // Newton reapproach/transfer: exit current furniture, retain the next lock.
   // Keep current furniture's root/head exit policy active. A new pointed
   // selection becomes a queued entry, never an immediate policy jump.
   const from=this.id;
   this.stage='exit';
   this._exitTargetMotion=null;
   if(this.lastRoot)this.exitPair=this.findExit(this.lastRoot,this.lastHeading,this.exitDistance);
   this._exitWindow=null;this._activeWindow=null;
   console.log(`[Furniture] ${from===id?'REAPPROACH':'TRANSFER'} atom=${from} -> ${id}; EXITING first`);
  }else {this.id=null;this.pair=null;this.stage='pending';}
  return true;
 }
 enterNearest(root){let best=null,dist=Infinity;
  for(const id of this.scene.active.keys()){
   const f=this.scene.get(id);if(!f||!f.asset.roots.length)continue;
   const n=this.scene.nearestSurface(id,root);if(n&&n.dist<dist){dist=n.dist;best=id;}
  }
  if(best==null)return false;return this.enter(best);
 }
 requestExit(root,heading){
  this._stallRetryKey=null;this._stallExit=false;this._stallExitStart=null;this._stallExitDir=null;this._activeWindow=null;
  if(this.stage==='turn'||this.stage==='approach'||this.stage==='pending'){this.reset();return true;}
  if(this.active){this.locked=null;this.manualTarget=null;this.manualFacing=null;this.stage='exit';this._exitTargetMotion=null;this.exitPair=this.findExit(root,heading,this.exitDistance);this._exitWindow=null;return true;}
  return false;
 }
 requestRefresh(root,heading){
  if(this.stage!=='active')return this.stage==='exit';
  const pair=this.selectPair(this.id,root,heading,true);
  if(pair){this.pair=pair;this._activeWindow=null;return true;}
  return false;
 }
 projectedPoint(point,direction,halfAngleDeg=.5,maxDistance=8){
  // Newton checks every occupied 0.025m cell. Our earlier sparse surface
  // sample could MISS an entire table at the exact same 0.5 degree cone.
  const xyLength=Math.hypot(direction[0],direction[1]);if(xyLength<.10)return null;
  const cos=Math.cos(halfAngleDeg*Math.PI/180),maxSq=maxDistance*maxDistance;
  let best=null,bestSq=maxSq;
  for(const id of this.scene.active.keys()){
   const f=this.scene.get(id);if(!f)continue;
   const a=f.asset,origin=this.scene.localXY(f,point);
   const localDir=quatRotate(quatConj(f.q),[direction[0]/xyLength,direction[1]/xyLength,0]);
   // Expensive dense scan happens only on a left-double-trigger event.
   // No per-physics-frame workload is added.
   for(let iy=0;iy<a.ny;iy++)for(let ix=0;ix<a.nx;ix++){
    const idx=iy*a.nx+ix;
    if(!a.occupied[idx]||a.heights[idx]<=0)continue;
    const dx=a.origin[0]+ix*a.resolution-origin[0];
    const dy=a.origin[1]+iy*a.resolution-origin[1];
    const ds=dx*dx+dy*dy;if(ds<1e-12||ds>bestSq)continue;
    const forward=dx*localDir[0]+dy*localDir[1];
    if(forward>0 && forward>=Math.sqrt(ds)*cos){
     const local=[a.origin[0]+ix*a.resolution,a.origin[1]+iy*a.resolution];
     best={id,world:this.scene.worldXY(f,local),dist:Math.sqrt(ds)};bestSq=ds;
    }
   }
  }
  return best;
 }
 // Newton manual lock: use a VIRTUAL player placed on the pointed cell,
 // facing toward the real controller. White/basic target is 0.5m ahead of
 // that virtual pose, not 0.15m from the cell as in the earlier Web build.
 // A reduced-distance / nearby-angle search is only a safety fallback.
 safePointedApproach(hit,hand){
  const outward=norm2([hand[0]-hit.world[0],hand[1]-hit.world[1]]);
  const free=xy=>{
   const near=this.scene.nearestOccupied(hit.id,xy);
   if(!near||near.dist>this.near+1e-6)return false;
   for(const id of this.scene.active.keys())if(!this.scene.outsideClearance(id,xy,.20))return false;
   return true;
  };
  // Match the Newton HMD target placement priority: first the nominal
  // 0.50m ray, then closer points along that ray, then angular alternatives.
  for(let r=.50;r>=.10-1e-9;r-=.025){
   const xy=[hit.world[0]+r*outward[0],hit.world[1]+r*outward[1]];
   if(free(xy))return {target:xy,facing:outward};
  }
  // The complete Newton obstacle/rescue planner has not been ported. This
  // fallback is explicitly a local approximation rather than a claimed match.
  const angleDeg=[0,5,-5,10,-10,15,-15,25,-25,40,-40,60,-60,90,-90,135,-135,180];
  for(let r=.50;r<=1.50+1e-9;r+=.05){
   for(const deg of angleDeg){
    const a=deg*Math.PI/180,c=Math.cos(a),sn=Math.sin(a);
    const dir=[outward[0]*c-outward[1]*sn,outward[0]*sn+outward[1]*c];
    const xy=[hit.world[0]+r*dir[0],hit.world[1]+r*dir[1]];
    if(free(xy))return {target:xy,facing:outward};
   }
  }
  return null;
 }
 // Newton _away_direction: nearest eligible root in the prevalidated pool,
 // not the closest COLLISION cell. This distinction matters for tall or
 // irregular furniture where the approach should prefer a climbable area.
 awayDirection(id,root){
  const f=this.scene.get(id);if(!f)return [1,0];
  const local=this.scene.localXY(f,root),roots=f.asset.roots;
  let closest=null,sq=Infinity;
  for(const r of roots){
   const dx=r[0]-local[0],dy=r[1]-local[1],v=dx*dx+dy*dy;
   if(v<sq){sq=v;closest=r;}
  }
  if(closest&&sq>1e-12){
   const target=this.scene.worldXY(f,closest);
   return norm2([root[0]-target[0],root[1]-target[1]]);
  }
  // Degenerate fallback: footprint centre, then local +X in world.
  const cloud=f.asset.occupiedXY;
  if(cloud.length){
   const sum=cloud.reduce((a,v)=>[a[0]+v[0],a[1]+v[1]],[0,0]);
   const ctr=this.scene.worldXY(f,[sum[0]/cloud.length,sum[1]/cloud.length]);
   if(d2(root,ctr)>1e-6)return norm2([root[0]-ctr[0],root[1]-ctr[1]]);
  }
  const q=f.q;
  return norm2(quatRotate(q,[1,0,0]));
 }
 // Exact walking observation override used by Newton during TURNING and
 // APPROACHING, before the actor normalizer. Keep both local inputs and
 // their world-space visualization equivalents.
 setWalkingCommand(root,heading,displacement,away){
  const localTarget=inHeading(displacement,heading);
  const localFacing=norm2(inHeading(away,heading));
  this.walkingOverride={
   target:[root[0]+displacement[0],root[1]+displacement[1]],
   facing:away.slice(),localTarget,localFacing,
  };
 }
 enterPointed(point,direction){
  // Three-way result matches Newton: null=no hit, false=unsafe lock, true=locked.
  const hit=this.projectedPoint(point,direction);
  if(!hit){console.log('[Furniture] POINT: no registered furniture within pointing cone');return null;}
  const safe=this.safePointedApproach(hit,point);
  if(!safe){console.warn(`[Furniture] ENTRY LOCK rejected atom=${hit.id}: no safe near-side walking target`);return false;}
  if(!this.enter(hit.id))return false;
  this.manualTarget=safe.target;this.manualFacing=safe.facing;
  this.cooldown.delete(hit.id);
  console.log(`[Furniture] ENTRY LOCK atom=${hit.id} point=${hit.world.map(x=>x.toFixed(2))} walking_target=${safe.target.map(x=>x.toFixed(2))}`);
  return true;
 }
 // Root/head pair stored in furniture-local coordinates to follow the furniture pose.
 selectPair(id,root,heading,exactMax=false){
  const f=this.scene.get(id);if(!f)return null;
  const local=this.scene.localXY(f,root),pool=f.asset.roots;
  if(!pool.length)return null;
  // Prefer nearest valid root with a head vector directed toward the agent's rear.
  let best=null,bestCost=Infinity;
  const rearWorld=[-Math.cos(heading),-Math.sin(heading),0];
  const localRear=quatRotate(quatConj(f.q),rearWorld),base=Math.atan2(localRear[1],localRear[0]);
  // The offline showcase explores the full 0..90-degree elevation range
  // when FIRST choosing the furniture head target. A blocked ray is skipped
  // by the existing geometry clearance test below. Explicit max-elevation
  // refresh and normal connected operation retain their original behavior.
  let angles;
  if(exactMax)angles=[this.maxElev];
  else if(this.demoHeadAngleRange){
   const [min,max]=this.demoHeadAngleRange;
   const sample=()=>{
    const v=Number(this.demoRandom());
    return min+(max-min)*(Number.isFinite(v)?Math.max(0,Math.min(1,v)):.5);
   };
   // First candidate is uniform across the full range; additional candidates
   // give low and high furniture surfaces a chance to find a clear head ray.
   angles=Array.from({length:10},sample);
   angles.push(max,(min+max)/2,min);
  }else angles=[this.maxElev,(this.minElev+this.maxElev)/2,this.minElev];
  const yawOffset=[0,12,-12,25,-25,40,-40,60,-60].map(d=>d*Math.PI/180);
  for(const r of pool){
   const cost=d2(r,local);if(cost>bestCost+0.15)continue;
   for(const elDeg of angles)for(const yaw of yawOffset){
    const el=elDeg*Math.PI/180,az=base+yaw;
    const end=[r[0]+Math.cos(az)*Math.cos(el)*this.headDistance,
               r[1]+Math.sin(az)*Math.cos(el)*this.headDistance,
               r[2]+Math.sin(el)*this.headDistance];
    let clear=true;
    for(let k=0;k<=12;k++){
     const u=k/12,p=[r[0]+(end[0]-r[0])*u,r[1]+(end[1]-r[1])*u,r[2]+(end[2]-r[2])*u];
     const [h]=f.asset.lookup(p);
     if(p[2]<h+this.targetClearance-1e-6){clear=false;break;}
    }
    if(clear){const value=cost+Math.abs(yaw)*.03;if(value<bestCost){bestCost=value;best=[r.slice(),end];}break;}
   }
  }
  if(!best){
   const r=pool.reduce((a,b)=>d2(b,local)<d2(a,local)?b:a);
   const end=[r[0],r[1],r[2]+this.headDistance];
   best=[r.slice(),end];
  }
  if(this.demoHeadAngleRange&&!exactMax&&best){
   const h=[best[1][0]-best[0][0],best[1][1]-best[0][1],best[1][2]-best[0][2]];
   const deg=Math.atan2(h[2],Math.hypot(h[0],h[1]))*180/Math.PI;
   console.log(`[Demo] Furniture head elevation=${deg.toFixed(1)} deg atom=${id}`);
  }
  return best;
 }
 // A stall extension changes only the desired target. The actual 292D
 // observation receives the interpolated pair, never a 1m teleport.
 _startExitTargetTransition(goal,elapsed){
  if(!this.exitPair){this.exitPair=goal;this._exitTargetMotion=null;return;}
  this._exitTargetMotion={from:this.exitPair.map(p=>p.slice()),
   to:goal.map(p=>p.slice()),start:elapsed};
 }
 _updateExitTargetTransition(elapsed){
  const m=this._exitTargetMotion;if(!m)return;
  const duration=Math.max(1e-3,this.exitTargetTransitionSeconds);
  const progress=(elapsed-m.start)/duration;
  const t=progress>=1-1e-9?1:Math.max(0,Math.min(1,progress));
  const eased=t*t*(3-2*t); // smoothstep: no velocity jump at either end
  this.exitPair=m.from.map((p,i)=>p.map((value,j)=>
   value+(m.to[i][j]-value)*eased));
  if(t>=1){this.exitPair=m.to;this._exitTargetMotion=null;}
 }
 worldPair(){
  if(!this.active||this.id==null)return null;
  if(this.stage==='exit'&&this.exitPair)return this.exitPair;
  // An exit target can be temporarily unavailable; continue using the
  // previous furniture target instead of crashing the 292D observation.
  const f=this.scene.get(this.id);if(!f||!this.pair)return null;
  return this.pair.map(p=>{
   const xy=this.scene.worldXY(f,p),z=p[2]+f.pose.pos[2]+f.asset.bottom;
   return [xy[0],xy[1],z];
  });
 }
 // Newton-style exit planner: prioritize the CURRENT AGENT heading, not
 // the direction away from the furniture's centre. A tall backrest (or other
 // surface >= current support + exitHighStep) blocks the entire ray beyond it.
 // Search forward +/-45 degrees first; only then consider side/rear exits.
 // Root and head are co-located in XY at the chosen safe ground point.
 findExit(root,heading,minDist=this.exitDistance,extraClearance=0){
  const f=this.scene.get(this.id);if(!f||!Number.isFinite(heading))return null;
  const origin=this.scene.localXY(f,root);
  const [localSurface,onFurniture]=f.asset.lookup(origin);
  const floorZ=f.pose.pos[2]+f.asset.bottom;
  const surfaceZ=localSurface+floorZ;
  const supportZ=onFurniture?Math.min(surfaceZ,root[2]):floorZ;
  // If a fall embeds the root BELOW the current seat surface, treat that
  // already-overlapping surface as the starting support. Otherwise every
  // ray would be rejected at distance zero, preventing any escape at all.
  // Still block newly encountered higher geometry (e.g. the backrest).
  const highLimit=Math.max(supportZ,onFurniture?surfaceZ:-Infinity)+this.exitHighStep;
  const minRadius=Math.max(0,minDist);
  const requiredClearance=this.exitDistance+extraClearance;
  const step=f.asset.resolution*.5;  // Newton's 0.5-cell ray sampling.
  const makeDirections=offsets=>offsets.map(offset=>{
   const angle=heading+offset;
   const unit=[Math.cos(angle),Math.sin(angle)];
   const local=quatRotate(quatConj(f.q),[unit[0],unit[1],0]);
   return {angle,unit,local,scanned:0,blockedAt:Infinity};
  });
  const forwardOffsets=Array.from({length:17},(_,i)=>(i-8)*Math.PI/32)
   .sort((a,b)=>Math.abs(a)-Math.abs(b));
  // -PI ... +PI sampled at 64 directions, priority by angular difference.
  const allOffsets=Array.from({length:64},(_,i)=>-Math.PI+i*Math.PI/32)
   .sort((a,b)=>Math.abs(a)-Math.abs(b));
  const safeDestination=xy=>{
   if(!this.scene.outsideClearance(this.id,xy,requiredClearance))return false;
   for(const id of this.scene.active.keys()){
    if(id!==this.id&&!this.scene.outsideClearance(id,xy,this.exitClearance))return false;
   }
   return true;
  };
  for(const offsets of [forwardOffsets,allOffsets]){
   const directions=makeDirections(offsets);
   // Same search order as Newton: near distances first, then directions.
   for(const maxRadius of [2,4,8]){
    for(let radius=.10;radius<=maxRadius+1e-8;radius+=.10){
     if(radius+1e-8<minRadius)continue;
     for(const ray of directions){
      // Cache the first high-surface intersection for each ray. Candidate
      // points BEYOND a tall backrest are never accepted as safe exits.
      if(ray.blockedAt<=radius+1e-8)continue;
      const end=Math.min(radius,8);
      while(ray.scanned<end-1e-8){
       ray.scanned=Math.min(ray.scanned+step,end);
       const local=[origin[0]+ray.scanned*ray.local[0],
                    origin[1]+ray.scanned*ray.local[1]];
       const [surface,occupied]=f.asset.lookup(local);
       if(occupied && surface+floorZ>=highLimit-1e-6){
        ray.blockedAt=ray.scanned;break;
       }
      }
      if(ray.blockedAt<=radius+1e-8)continue;
      const xy=[root[0]+radius*ray.unit[0],root[1]+radius*ray.unit[1]];
      if(!safeDestination(xy))continue;
      return [[xy[0],xy[1],.75],[xy[0],xy[1],1.20]];
     }
    }
   }
  }
  return null;
 }
 // Newton FurnitureInference: root_inside takes priority over the committed
 // entry lock, including a pending TURN/APPROACH to another furniture. Merely
 // getting close to an incidental furniture does NOT activate its policy.
 // An incidental intrusion runs that furniture's 292D exit policy immediately
 // while preserving the original pointed furniture and its frozen basic goal.
 rootIntrusionWhileLocked(root,heading){
  if(this.locked===null || !['pending','turn','approach'].includes(this.stage))return false;
  const choices=[];
  for(const id of this.scene.active.keys()){
   const f=this.scene.get(id);
   if(!f||!f.asset.roots.length)continue;
   if(!this.scene.lookupWorld(id,root)[1])continue;
   const nearest=this.scene.nearestOccupied(id,root);
   choices.push({id,dist:nearest?.dist??Infinity});
  }
  if(!choices.length)return false;
  // Newton's KD-tree candidate ordering: nearest occupied surface first.
  choices.sort((a,b)=>a.dist-b.dist||String(a.id).localeCompare(String(b.id)));
  const id=choices[0].id,locked=this.locked;
  this.id=id;
  this.pair=this.selectPair(id,root,heading);
  this.enterOrigin=null;
  this.walkingOverride=null;
  this._activeWindow=null;
  this._exitWindow=null;
  this._exitTargetMotion=null;
  this.exitPair=null;
  if(id!==locked){
   // Do not consume the lock on the intended furniture. Its manualTarget
   // and manualFacing are deliberately retained through this exit phase.
   this.stage='exit';
   this.exitPair=this.findExit(root,heading,this.exitDistance);
   console.log(`[Furniture] EXITING incidental atom=${id}; destination=${locked}`);
  }else{
   // Reaching the selected furniture directly skips TURN/APPROACH.
   this._stallRetryKey=null;
   this.stage='active';
   this.manualTarget=null;
   this.manualFacing=null;
  }
  console.log(`[Furniture] atom=${id} enter reason=root_inside (skip TURNING)`);
  return true;
 }
 update(root,heading,now,hmdXY=null,canTurn=true,basicXY=null){
  this.walkingOverride=null;this.lastRoot=root;this.lastHeading=heading;
  this.approachInfo={phase:this.stage,atom:this.locked??this.id,basicDistance:basicXY?d2(root,basicXY):null,
   nearestDistance:null,turnErrorDeg:null,active:false,localPosition:null,localFacing:null,worldTarget:null,worldFacing:null};
  if(this.id!==null&&!this.scene.get(this.id)){this.reset();return false;}
  if(this.locked!==null&&!this.scene.get(this.locked)){this.reset();return false;}
  const elapsed=now/1000;
  for(const [id,end] of this.cooldown)if(elapsed>=end)this.cooldown.delete(id);
  // A fall into any registered furniture footprint must be handled before
  // the pending lock restricts candidates to its own furniture. This mirrors
  // Newton's inside_candidates priority even when walking to a different one.
  this.rootIntrusionWhileLocked(root,heading);
  if(this.stage==='idle'||this.stage==='pending'){
   const candidates=[];
   for(const id of this.scene.active.keys()){
    const f=this.scene.get(id);
    if(!f||!f.asset.roots.length||this.cooldown.has(id))continue;
    if(this.stage==='pending'&&this.locked!==null&&id!==this.locked)continue;
    const nearest=this.scene.nearestOccupied(id,root),inside=this.scene.lookupWorld(id,root)[1];
    const playerInside=hmdXY?this.scene.lookupWorld(id,hmdXY)[1]:false;
    // Automatic stall retry can start TURNING even when its exit waypoint
    // has taken the root beyond the ordinary 0.90m proximity gate.
    const retryPending=this._stallRetryKey===id&&this.locked===id;
    const admitted=inside||retryPending||(nearest&&nearest.dist<=this.near&&(playerInside||id===this.locked));
    // Newton starts a manual locked TURN only once the agent reaches the
    // WHITE/basic target within 0.30m. Actual root intrusion skips this gate.
    // GUI Enter Nearest has no virtual/manual target: it is not a pointing lock.
   const basicReady=(!this.manualTarget || id!==this.locked || !basicXY ||
                     d2(root,basicXY)<=this.basicGate);
   if(admitted&&(inside||basicReady))candidates.push({id,near:nearest,inside});
   }
   candidates.sort((a,b)=>Number(b.inside)-Number(a.inside)||(a.near?.dist??1e9)-(b.near?.dist??1e9));
   if(candidates.length){
    const a=candidates[0];
    // Newton waits for recovery readiness before starting turning. Do not
    // enter the Furniture policy just because the agent is within 0.45m.
    if(a.inside){
     this.id=a.id;this.stage='active';this.pair=this.selectPair(this.id,root,heading);
     this._stallRetryKey=null;this.manualTarget=null;this.manualFacing=null;
    }else if(canTurn){
     this.id=a.id;this.stage='turn';
     this._stallRetryKey=null;
     console.log(`[Furniture] atom=${this.id} TURN START; dist=${a.near.dist.toFixed(3)}`);
    }else {this.stage='pending';this.id=null;}
   }else if(this.locked!==null){
    // Newton keeps its frozen white/basic goal untouched while waiting for
    // the 0.30m gate. Do not replace its player-facing observation here.
    this.stage='pending';
   }else if(this.stage==='pending')this.stage='idle';
  }
  if(this.stage==='turn'||this.stage==='approach'){
   const near=this.scene.nearestOccupied(this.id,root);if(!near){this.reset();return false;}
   // Newton's inside_candidates branch bypasses TURNING and enters Furniture
   // immediately if the root actually penetrated the current furniture.
   if(this.scene.lookupWorld(this.id,root)[1]){
    this.pair=this.selectPair(this.id,root,heading);this.stage='active';
    this._stallRetryKey=null;this.manualTarget=null;this.manualFacing=null;this.walkingOverride=null;
    console.log(`[Furniture] atom=${this.id} enter reason=root_inside (skip TURNING)`);
   }else{
   const away=this.awayDirection(this.id,root);
   const diff=Math.acos(Math.max(-1,Math.min(1,Math.cos(heading)*away[0]+Math.sin(heading)*away[1])))*180/Math.PI;
   this.approachInfo.nearestDistance=near.dist;
   this.approachInfo.turnErrorDeg=diff;
   if(this.stage==='turn'&&diff<=this.turnAngleDeg){
    this.stage='approach';this.enterOrigin=root.slice();
    console.log(`[Furniture] atom=${this.id} TURN COMPLETE error_deg=${diff.toFixed(1)}; APPROACH START`);
   }
   if(this.stage==='turn'){
    // During TURNING, continue steering the Walking position observation
    // toward the visible WHITE/basic target, instead of forcing a zero
    // displacement (which previously put the green/amber markers at Root).
    // Only the heading direction is overridden to face away from furniture.
    // This is intentional user-requested behavior, different from the
    // original Newton zero-position TURNING command.
    const whiteBasic=basicXY??this.manualTarget;
    const displacement=whiteBasic?
      [whiteBasic[0]-root[0],whiteBasic[1]-root[1]]:[0,0];
    this.setWalkingCommand(root,heading,displacement,away);
   }else {
    // Newton approaches the nearest OCCUPIED cell, stopping at 0.10m.
    const into=norm2([near.world[0]-root[0],near.world[1]-root[1]]);
    const step=Math.max(0,near.dist-this.approachDistance);
    const displacement=[step*into[0],step*into[1]];
    if(near.dist<=this.switchDistance||this.scene.lookupWorld(this.id,root)[1]){
     this.pair=this.selectPair(this.id,root,heading);this.stage='active';this.walkingOverride=null;
     this._stallRetryKey=null;this.manualTarget=null;this.manualFacing=null;
     console.log(`[Furniture] atom=${this.id} APPROACH COMPLETE distance=${near.dist.toFixed(3)}; furniture policy ON`);
    }else this.setWalkingCommand(root,heading,displacement,away);
   }
   if(this.walkingOverride){
    this.approachInfo.active=true;
    this.approachInfo.localPosition=this.walkingOverride.localTarget.slice();
    this.approachInfo.localFacing=this.walkingOverride.localFacing.slice();
    this.approachInfo.worldTarget=this.walkingOverride.target.slice();
    this.approachInfo.worldFacing=this.walkingOverride.facing.slice();
   }
   }
  }
  if(this.stage==='active'){
   const inside=this.scene.lookupWorld(this.id,root)[1];
   const pair=this.worldPair();
   const targetZ=pair?.[0]?.[2];
   // Automatic retry requires a valid Furniture root target and a stalled
   // root OUTSIDE the occupied footprint. Do NOT gate on the height gap
   // between the target and current root: even near-level/below-root goals
   // can become stuck. Keep the XY/Z motion and target-change guards.
   if(!inside&&Number.isFinite(targetZ)){
    let w=this._activeWindow;
    if(!w||Math.abs(w.targetZ-targetZ)>this.stallZMotion){
     w={t:elapsed,targetZ,loZ:root[2],hiZ:root[2],loX:root[0],hiX:root[0],loY:root[1],hiY:root[1]};
    }else{
     w.loZ=Math.min(w.loZ,root[2]);w.hiZ=Math.max(w.hiZ,root[2]);
     w.loX=Math.min(w.loX,root[0]);w.hiX=Math.max(w.hiX,root[0]);
     w.loY=Math.min(w.loY,root[1]);w.hiY=Math.max(w.hiY,root[1]);
     if(w.hiZ-w.loZ>this.stallZMotion||
        Math.hypot(w.hiX-w.loX,w.hiY-w.loY)>this.stallRootMotion){
      w={t:elapsed,targetZ,loZ:root[2],hiZ:root[2],loX:root[0],hiX:root[0],loY:root[1],hiY:root[1]};
     }
    }
    this._activeWindow=w;
    if(elapsed-w.t>=this.stallTime){
     const escape=this.findExit(root,heading,this.exitDistance);
     // Never switch to EXIT without a valid target: the 292D furniture
     // observation must continue to receive a meaningful root/head goal.
     this._activeWindow=null;
     if(escape){
      this._stallRetryKey=this.id;
      this._stallExit=true;
      this._stallExitStart=root.slice();
      this._stallExitDir=norm2([escape[0][0]-root[0],escape[0][1]-root[1]]);
      this.locked=this.id;
      this.manualTarget=null;this.manualFacing=null;
      this.stage='exit';this.exitPair=escape;this._exitTargetMotion=null;this._exitWindow=null;
      console.log(`[Furniture] STALL RETRY atom=${this.id}; EXITING target=${escape[0].map(v=>v.toFixed(3))}`);
     }else{
      console.warn(`[Furniture] STALL RETRY atom=${this.id}; no safe exit target, keeping Furniture`);
     }
    }
   }else this._activeWindow=null;
  }
  if(this.stage==='exit'){
   // Apply the scheduled smooth retreat before testing this tick for a new
   // stall extension. Both root/head references move in sync over 0.8s.
   this._updateExitTargetTransition(elapsed);
   // Mirror Newton's ordinary exit completion: the root must be OUTSIDE the
   // compound shape and clear of its XY obstacle footprint. Do not require
   // reaching a particular exit waypoint: stall fallback moves that waypoint
   // farther away, previously keeping Furniture active even after escape.
   const outside=[...this.scene.active.keys()].every(id=>
      this.scene.outsideClearance(id,root,this.exitClearance));
   // Stall retry often starts OUTSIDE the occupied footprint, potentially
   // already clear by 0.15 m. Avoid immediate success, but do not chase the
   // generic 0.60 m exit waypoint (or its 1.0 m stall extension). Make a
   // short, deliberate displacement along the originally chosen safe exit
   // ray, then return to Walking/Recovery for the same-furniture reapproach.
   const retryProgress=(this._stallExit&&this._stallExitStart&&this._stallExitDir)?
      (root[0]-this._stallExitStart[0])*this._stallExitDir[0]+
      (root[1]-this._stallExitStart[1])*this._stallExitDir[1]:0;
   const retryReached=!this._stallExit||retryProgress>=this.stallRetryEscapeStep-1e-6;
   if(outside&&retryReached){
    const old=this.id;
    // Explicit furniture transfer retains its frozen manual walking target.
    // An automatic retry has no manual target but MUST keep the same ID.
    const transfer=(this.locked!==null&&
          (this.manualTarget!==null||this._stallRetryKey===this.locked))?
      {id:this.locked,target:this.manualTarget?.slice()??null,
       facing:this.manualFacing?.slice()??null,retry:this._stallRetryKey===this.locked}:null;
    if(!transfer||transfer.id!==old)this.cooldown.set(old,elapsed+5);
    this.reset();
    if(transfer){
     this.locked=transfer.id;this.manualTarget=transfer.target;this.manualFacing=transfer.facing;
     this.stage='pending';this.cooldown.delete(transfer.id);
     if(transfer.retry){
      this._stallRetryKey=transfer.id; // bypass 0.90m proximity on one retry
      console.log(`[Furniture] STALL RETRY atom=${old}; EXIT COMPLETE -> immediate REAPPROACH`);
     }else console.log(`[Furniture] atom=${old} EXIT COMPLETE -> ENTRY LOCK atom=${transfer.id}`);
    }else console.log(`[Furniture] atom=${old} EXIT COMPLETE (XY clearance=${this.exitClearance.toFixed(3)}m); return to walking/recovery`);
    return false;
   }
   if(!this.exitPair)this.exitPair=this.findExit(root,heading);
   if(!this._exitWindow)this._exitWindow={t:elapsed,start:root.slice(),minDist:this.exitDistance};
   const w=this._exitWindow;
   if(elapsed-w.t>=this.exitStallTime){
    if(d2(w.start,root)<.03){
     if(this._stallExit){
      // Automatic retry: a fixed short exit is enough. The generic long
      // exit-stall fallback would repeatedly move the waypoint farther away
      // and unnecessarily keep the Furniture policy engaged.
      console.log(`[Furniture] STALL RETRY atom=${this.id}; hold nearby exit target (no distance extension)`);
     }else{
      // Ordinary manual/transferred exit extends the root/head target by 1.0m per stall.
      const currentDistance=this.exitPair?d2(root,this.exitPair[0]):0;
      const requestedDistance=Math.max(w.minDist,currentDistance)+this.exitExtraDistance;
      const farther=this.findExit(root,heading,requestedDistance);
      if(farther){
       this._startExitTargetTransition(farther,elapsed);
       w.minDist=requestedDistance;
      }
      console.log(`[Furniture] atom=${this.id} exit stalled, +${this.exitExtraDistance.toFixed(2)}m target${farther?"":" unavailable"}`);
     }
    }
    this._exitWindow={t:elapsed,start:root.slice(),minDist:w.minDist};
   }
  }
  this.approachInfo.phase=this.stage;
  this.approachInfo.atom=this.locked??this.id;
  if(this.approachInfo.nearestDistance==null && this.locked!==null)
   this.approachInfo.nearestDistance=this.scene.nearestOccupied(this.locked,root)?.dist??null;
  return this.active;
 }
 contactRefresh(root,head,heading,contactActive,now){
  if(!contactActive||this.stage!=='active'||now<this._refreshAt)return;
  this._refreshAt=now+100;
  const f=this.scene.get(this.id);if(!f||!this.pair)return;
  const [height,inside]=f.asset.lookup(this.scene.localXY(f,root));if(!inside)return;
  const cur=this.pair;
  const oldv=cur[1].map((v,i)=>v-cur[0][i]);const oldElev=Math.atan2(oldv[2],Math.hypot(oldv[0],oldv[1]));
  const targetLocal=this.scene.localXY(f,root),headLocal=this.scene.localXY(f,head);
  const currentHeadZ=head[2]-f.pose.pos[2]-f.asset.bottom;
  let best=null,cost=Infinity;
  const nearby=f.asset.roots.filter(r=>d2(r,targetLocal)<.35).sort((a,b)=>d2(a,targetLocal)-d2(b,targetLocal)).slice(0,128);
  for(const r of nearby){
   for(let el=0;el<=oldElev+1e-6;el+=Math.PI/30){
    const rear=quatRotate(quatConj(f.q),[-Math.cos(heading),-Math.sin(heading),0]);
    const az=Math.atan2(headLocal[1]-r[1],headLocal[0]-r[0]);
    const end=[r[0]+this.headDistance*Math.cos(el)*Math.cos(az),r[1]+this.headDistance*Math.cos(el)*Math.sin(az),r[2]+this.headDistance*Math.sin(el)];
    const score=(Math.hypot(r[0]-targetLocal[0],r[1]-targetLocal[1],r[2]-(root[2]-f.pose.pos[2]-f.asset.bottom))+
                 Math.hypot(end[0]-headLocal[0],end[1]-headLocal[1],end[2]-currentHeadZ))*.5;
    if(score<cost){cost=score;best=[r.slice(),end];}
   }
  }
  if(best){
   const currentScore=(Math.hypot(cur[0][0]-targetLocal[0],cur[0][1]-targetLocal[1])+
                       Math.hypot(cur[1][0]-headLocal[0],cur[1][1]-headLocal[1],cur[1][2]-currentHeadZ))*.5;
   if(currentScore-cost>.015)this.pair=best;
  }
 }
}
