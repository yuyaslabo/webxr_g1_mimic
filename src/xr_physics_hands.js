// Two free-joint palm boxes, appended AFTER the trained G1. No new actuator
// or observation channels. Capped world-space PD keeps tracking finite.
const SIDES=['left','right'];
const park=i=>[0,0,1000+2*i];
export function addXRHandsXML(xml){
 if(!xml.includes('</worldbody>'))throw Error('MJCF missing worldbody');
 const bodies=SIDES.map((name,i)=>`<body name="xr_${name}_hand" pos="0 0 ${park(i)[2]}" gravcomp="1">
 <freejoint name="xr_${name}_free"/>
 <geom name="xr_${name}_palm" type="box" size="0.045 0.028 0.065" mass="0.5" friction="0.8 0.005 0.0001" contype="1" conaffinity="1" rgba="0.3 0.7 1 1"/>
 </body>`).join('\n');
 return xml.replace('</worldbody>',`${bodies}\n</worldbody>`);
}
const cap=(v,max)=>{const n=Math.hypot(...v);return n>max?v.map(x=>x*max/n):v;};
const mul=(a,b)=>[a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]];
// Local palm-box rotation offsets, in degrees (intrinsic XYZ).
function offsetQuaternion({x,y,z}){
 const [a,b,c]=[x,y,z].map(v=>v*Math.PI/360);
 return mul(mul([Math.sin(a),0,0,Math.cos(a)],[0,Math.sin(b),0,Math.cos(b)]),[0,0,Math.sin(c),Math.cos(c)]);
}
const conj=q=>[-q[0],-q[1],-q[2],q[3]];
const rotate=(q,v)=>mul(mul(q,[...v,0]),conj(q)).slice(0,3);
export function orientationError(target,current){
 const q=mul(target,conj(current));const sign=q[3]<0?-1:1;
 const n=Math.hypot(q[0],q[1],q[2]);if(n<1e-8)return [0,0,0];
 const angle=2*Math.atan2(n,Math.abs(q[3]));return q.slice(0,3).map(v=>sign*v*angle/n);
}
export class XRPhysicsHands {
 constructor(model,data,mujoco,robotBodies){
  Object.assign(this,{model,data,mujoco,enabled:true,kp:1400,kd:35,maxForce:430,rotKp:6,rotKd:.10,maxTorque:1.5,timeoutMs:150,contact:false});
  // Keep settings independent of transient tracking and physics resets.
  this.rotationOffset={left:{x:60,y:0,z:90},right:{x:60,y:0,z:90}};
  this.robotBodies=new Set(robotBodies);this.hands={};this.warned=false;
  for(const [i,name] of SIDES.entries()){
   const id=(kind,n)=>mujoco.mj_name2id(model,mujoco.mjtObj[kind].value,n);
   const body=id('mjOBJ_BODY',`xr_${name}_hand`),joint=id('mjOBJ_JOINT',`xr_${name}_free`),geom=id('mjOBJ_GEOM',`xr_${name}_palm`);
   if(Math.min(body,joint,geom)<0)throw Error('Missing XR hand MJCF');
   this.hands[name]={name,body,geom,qp:model.jnt_qposadr[joint],qv:model.jnt_dofadr[joint],park:park(i),target:null,active:false,at:-Infinity};
  }
 }
 set(name,pose,now){const h=this.hands[name];h.target=pose;h.at=now;}
 invalidate(name){this.hands[name].target=null;}
 reset(){for(const h of Object.values(this.hands)){h.target=null;h.active=false;h.at=-Infinity;this.teleport(h,h.park,[0,0,0,1]);}this.contact=false;}
 teleport(h,p,q){this.data.qpos.set(p,h.qp);this.data.qpos.set([q[3],q[0],q[1],q[2]],h.qp+3);this.data.qvel.fill(0,h.qv,h.qv+6);}
 apply(now){
  let moved=false;
  for(const h of Object.values(this.hands)){
   const valid=this.enabled&&h.target&&now-h.at<=this.timeoutMs;
   if(!valid){if(h.active){this.teleport(h,h.park,[0,0,0,1]);h.active=false;moved=true;}continue;}
   const t=h.target;
   // Post-multiply: rotate in the tracked palm's local frame, not world axes.
   // Never modify the XR input sample (shared with grab and pointing).
   const targetQuat=mul(t.quat,offsetQuaternion(this.rotationOffset[h.name]));
   if(!h.active){this.teleport(h,t.pos,targetQuat);h.active=true;moved=true;}
   const p=Array.from(this.data.qpos.slice(h.qp,h.qp+3));
   const q=[this.data.qpos[h.qp+4],this.data.qpos[h.qp+5],this.data.qpos[h.qp+6],this.data.qpos[h.qp+3]];
   const v=Array.from(this.data.qvel.slice(h.qv,h.qv+3));
   const w=rotate(q,Array.from(this.data.qvel.slice(h.qv+3,h.qv+6)));
   const force=cap(t.pos.map((x,i)=>this.kp*(x-p[i])-this.kd*v[i]),this.maxForce);
   const torque=cap(orientationError(targetQuat,q).map((x,i)=>this.rotKp*x-this.rotKd*w[i]),this.maxTorque);
   this.data.xfrc_applied.set([...force,...torque],6*h.body);
  }
  // Free-joint pose changes are rare; refresh derived transforms immediately.
  if(moved)this.mujoco.mj_forward(this.model,this.data);
 }
 readContact(){
  this.contact=false;
  const active=new Set(Object.values(this.hands).filter(h=>h.active).map(h=>h.geom));
  if(!active.size)return false;
  let contacts;
  try{
   contacts=this.data.contact;
   const count=this.data.ncon??contacts?.size?.()??contacts?.length??0;
   for(let i=0;i<count;i++){
    const c=typeof contacts.get==='function'?contacts.get(i):contacts[i];if(!c)continue;
    try{
     let a=c.geom1,b=c.geom2;
     if(a==null||b==null){const pair=c.geom;a=pair?.[0];b=pair?.[1];}
     if(c.efc_address===-1)continue;
     if((active.has(a)&&this.robotBodies.has(this.model.geom_bodyid[b]))||(active.has(b)&&this.robotBodies.has(this.model.geom_bodyid[a]))){this.contact=true;break;}
    }finally{c.delete?.();}
   }
  }catch(e){if(!this.warned){this.warned=true;console.warn('[XR Hands] contact API unavailable; grab refresh remains available',e);}}
  finally{contacts?.delete?.();}
  return this.contact;
 }
}
