// Time-ramped OU noise fallback for Recovery and Furniture EXIT.
// Detection uses root translation and quaternion rotation. The GUI baseline
// is never modified; a sustained stall ramps smoothly up to maxStd.
const pointDistance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
function rotationDegrees(a,b){
  if(!a||!b)return 0;
  const na=Math.hypot(...a),nb=Math.hypot(...b);
  if(na<1e-8||nb<1e-8)return 0;
  const dot=Math.abs(a.reduce((sum,v,i)=>sum+v*b[i],0)/(na*nb));
  return 2*Math.acos(Math.min(1,Math.max(0,dot)))*180/Math.PI;
}
export class StallNoiseFallback {
  constructor({stallMs=2000, furnitureExitStallMs=1000, rampMs=5000,
    cooldownMs=2000, positionM=.07, rotationDeg=20,
    escapePositionM=.12, escapeRotationDeg=30, maxStd=.08}={}){
    Object.assign(this,{stallMs,furnitureExitStallMs,rampMs,cooldownMs,positionM,
      rotationDeg,escapePositionM,escapeRotationDeg,maxStd});
    this.reset();
  }
  reset(){
    this.active=false;this.mode=null;this.lastNow=0;
    this.anchorPos=null;this.anchorRot=null;this.anchorAt=0;
    this.boostPos=null;this.boostRot=null;this.startedAt=0;this.cooldownUntil=0;
  }
  _anchor(pos,rot,now){this.anchorPos=[...pos];this.anchorRot=rot?[...rot]:null;this.anchorAt=now;}
  // Return undefined for the normal GUI StdDev; override only while stalled.
  // Noise starts at the current GUI baseline and rises linearly to maxStd.
  effectiveStd(baseline){
    if(!this.active)return undefined;
    const base=Number.isFinite(baseline)?Math.max(0,baseline):0;
    const progress=Math.max(0,Math.min(1,(this.lastNow-this.startedAt)/Math.max(1,this.rampMs)));
    return base+(Math.max(base,this.maxStd)-base)*progress;
  }
  // 'boost' and 'normal' denote state transitions, not individual samples.
  // mode must be 'recovery' or 'furniture_exit'; all others cancel.
  update(mode,rootPos,rootRot,nowMs){
    if(!['recovery','furniture_exit'].includes(mode)||
       !(Array.isArray(rootPos)||ArrayBuffer.isView(rootPos))||
       rootPos.length<3||!Number.isFinite(nowMs)||
       ![0,1,2].every(i=>Number.isFinite(rootPos[i]))){
      const wasActive=this.active;
      this.reset();
      return wasActive?'normal':null;
    }
    const pos=Array.from(rootPos).slice(0,3);
    const rot=rootRot?.length===4&&Array.from(rootRot).every(Number.isFinite)?Array.from(rootRot):null;
    if(this.mode!==mode){
      const wasActive=this.active;
      this.reset();this.mode=mode;this.lastNow=nowMs;this._anchor(pos,rot,nowMs);
      return wasActive?'normal':null;
    }
    this.lastNow=nowMs;
    if(!this.anchorPos){this._anchor(pos,rot,nowMs);return null;}
    if(nowMs<this.anchorAt){
      const wasActive=this.active;this.reset();this.mode=mode;this.lastNow=nowMs;
      this._anchor(pos,rot,nowMs);return wasActive?'normal':null;
    }
    if(this.active){
      const moved=pointDistance(pos,this.boostPos)>=this.escapePositionM||
        rotationDegrees(rot,this.boostRot)>=this.escapeRotationDeg;
      if(moved){
        this.active=false;this._anchor(pos,rot,nowMs);
        this.cooldownUntil=nowMs+this.cooldownMs;
        return 'normal';
      }
      // No fixed-duration pulse: a continued stall reaches and holds 0.08.
      return null;
    }
    if(pointDistance(pos,this.anchorPos)>=this.positionM||
       rotationDegrees(rot,this.anchorRot)>=this.rotationDeg){
      this._anchor(pos,rot,nowMs);
    }
    const requiredMs=mode==='furniture_exit'?this.furnitureExitStallMs:this.stallMs;
    if(nowMs>=this.cooldownUntil&&nowMs-this.anchorAt>=requiredMs){
      this.active=true;this.boostPos=pos;this.boostRot=rot;this.startedAt=nowMs;
      return 'boost';
    }
    return null;
  }
}
// Preserve the earlier public class name for any importing integrations.
export {StallNoiseFallback as RecoveryStallNoise};
