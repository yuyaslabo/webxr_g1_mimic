// WebXR tracking is expressed in Three.js world space (Y-up). The simulation
// worldGroup is Rx(-90 deg), so its inverse maps poses into MuJoCo (Z-up).
export const xrPosition = p => [p.x, -p.z, p.y];
export const xrRotation = q => [q.x, -q.z, q.y, q.w]; // basis change, XYZW
export function xrForward(q) {
  const {x,y,z,w}=q;
  // Rotate WebXR's local -Z, then map the vector into MuJoCo.
  return [-2*(x*z+y*w), 1-2*(x*x+y*y), -2*(y*z-x*w)];
}
export function headingFromForward(f, previous=[0,0,0,1]) {
  if(Math.hypot(f[0],f[1])<.10)return previous;
  const h=Math.atan2(f[1],f[0])/2;
  return [0,0,Math.sin(h),Math.cos(h)];
}
export const deadzone = (v,d=.18) => Math.abs(v)<d?0:Math.sign(v)*(Math.abs(v)-d)/(1-d);
export class XRInput {
  constructor(origin, settings={}) {
    this.origin=origin;this.settings=settings;this.last=null;this.snapReady=true;
  }
  reset(){this.last=null;this.snapReady=true;}
  sample(frame,space,stamp){
    if(!frame||!space||frame.session.visibilityState==='hidden'){this.reset();return null;}
    const view=frame.getViewerPose(space);
    if(!view){this.reset();return null;}
    const p=view.transform.position,q=view.transform.orientation;
    const dt=this.last===null?0:Math.max(0,Math.min(.05,(stamp-this.last)/1000));this.last=stamp;
    const sources=Array.from(frame.session.inputSources);
    const left=sources.find(s=>s.handedness==='left'&&s.gamepad?.mapping==='xr-standard');
    const right=sources.find(s=>s.handedness==='right'&&s.gamepad?.mapping==='xr-standard');
    // Origin is translation only. Snap turn rotates the reference space via a
    // yaw applied to all input poses and the camera's parent (about the head).
    const focused=frame.session.visibilityState==='visible';
    const a=focused?(right?.gamepad?.axes?.[2]??0):0;
    const yaw=this.origin.rotation.y;
    if(Math.abs(a)<.25)this.snapReady=true;
    if(this.snapReady&&Math.abs(a)>.75){
      this.snapReady=false;
      const next=yaw-Math.sign(a)*Math.PI/6;
      const before=this.rotate(p,yaw),after=this.rotate(p,next);
      this.origin.position.x+=before.x-after.x;this.origin.position.z+=before.z-after.z;
      this.origin.rotation.y=next;
    }
    const worldQ=this.rotateQuat(q);
    const f=xrForward(worldQ),len=Math.hypot(f[0],f[1]);
    if(focused&&len>.10&&left?.gamepad){
      const side=deadzone(left.gamepad.axes[2]??0),ahead=-deadzone(left.gamepad.axes[3]??0);
      const scale=(this.settings.moveSpeed??1.0)*dt/Math.max(1,Math.hypot(side,ahead));
      const fx=f[0]/len,fy=f[1]/len;
      this.origin.position.x+=(fx*ahead+fy*side)*scale;
      this.origin.position.z-=(fy*ahead-fx*side)*scale;
    }
    const hands={};
    // When focus is lost, retain head rendering but invalidate all hand input.
    if(frame.session.visibilityState==='visible')for(const s of sources){
      if(!['left','right'].includes(s.handedness)||s.targetRayMode!=='tracked-pointer'||!s.gamepad)continue;
      const grip=s.gripSpace&&frame.getPose(s.gripSpace,space);
      const ray=frame.getPose(s.targetRaySpace,space);
      if(!grip||!ray)continue;
      const t=grip.transform,r=ray.transform;
      const trigger=s.gamepad.buttons[0]?.value??0;
      hands[s.handedness]={pos:xrPosition(this.worldPosition(t.position)),
        rayPos:xrPosition(this.worldPosition(r.position)),quat:xrRotation(this.rotateQuat(t.orientation)),forward:xrForward(this.rotateQuat(r.orientation)),trigger};
    }
    return {player:xrPosition(this.worldPosition(p)),forward:f,hands,at:performance.now()};
  }
  rotate(p,yaw=this.origin.rotation.y){const c=Math.cos(yaw),s=Math.sin(yaw);return {x:c*p.x+s*p.z,y:p.y,z:-s*p.x+c*p.z};}
  worldPosition(p){const v=this.rotate(p),o=this.origin.position;return {x:v.x+o.x,y:v.y+o.y,z:v.z+o.z};}
  rotateQuat(q){const h=this.origin.rotation.y/2,s=Math.sin(h),c=Math.cos(h);return {x:c*q.x+s*q.z,y:c*q.y+s*q.w,z:c*q.z-s*q.x,w:c*q.w-s*q.y};}
}
