// Newton-compatible VR direct grab; deliberately separate from physical palm contact.
// Uses WebXR positions/triggers and MuJoCo xfrc_applied at the selected body.
// A startup release sample is required before the first grab can engage.
export class VRDirectGrab {
  constructor(opts={}) {
    this.enabled=opts.enabled??true;
    this.radius=opts.radius??.30;
    this.kp=opts.kp??600;
    this.kd=opts.kd??30;
    this.maxForce=opts.maxForce??500;
    this.timeoutMs=opts.timeoutMs??150;
    this.leftStatus='none';this.rightStatus='none';this.peakForce=0;
    this.reset();
  }
  reset() {
    this.hands={
      left:{pressed:false,armed:false,body:null,hand:null,trigger:0,at:-Infinity},
      right:{pressed:false,armed:false,body:null,hand:null,trigger:0,at:-Infinity}
    };
    this.lastBody=new Map();this.leftStatus='none';this.rightStatus='none';this.peakForce=0;
  }
  releaseAll(){
    for(const name of ['left','right']){
      const h=this.hands[name];h.body=null;h.pressed=false;h.armed=false;
      this[name+'Status']='none';
    }
    this.lastBody.clear();this.peakForce=0;
  }
  invalidate(name){
    const h=this.hands[name];if(!h)return;
    h.body=null;h.pressed=false;h.armed=false;h.hand=null;
    this[name+'Status']='none';
  }
  updateHand(name,trigger,hand,now,bodyPositions,bodyMap,contactBodyMap){
    const h=this.hands[name];if(!h)return;
    if(!Number.isFinite(trigger)||!hand.every(Number.isFinite)){
      this.invalidate(name);return;
    }
    h.hand=hand.slice();h.trigger=trigger;h.at=now;
    if(trigger<=.10){
      const had=h.body!==null;
      h.body=null;h.pressed=false;h.armed=true;
      this[name+'Status']='none';
      return had?null:undefined;
    }
    if(trigger>=.25 && !h.pressed){
      h.pressed=true;
      if(!h.armed || !this.enabled || !bodyPositions || !bodyMap)return;
      // Newton chooses the nearest body among its contact-body mapping, not
      // just the robot's hands. Keep the same body subset and 0.3m threshold.
      let closest=null,minDist=Infinity;
      for(const idx of new Set(Object.values(contactBodyMap))){
        const bodyId=bodyMap[idx];
        if(!Number.isInteger(bodyId) || bodyId<0 || bodyPositions.length<3*bodyId+3)continue;
        const t=3*bodyId;
        const d=Math.hypot(bodyPositions[t]-hand[0],bodyPositions[t+1]-hand[1],bodyPositions[t+2]-hand[2]);
        if(d<minDist){minDist=d;closest=bodyId;}
      }
      if(minDist<this.radius){
        h.body=closest;
        this[name+'Status']=`body ${closest}`;
        return closest;
      }
      return null;
    }
    return undefined;
  }
  applyForces(forces,bodyPositions,simTime,now){
    this.peakForce=0;
    if(!this.enabled)return;
    for(const name of ['left','right']){
      const h=this.hands[name];
      if(now-h.at>this.timeoutMs){
        h.body=null;h.pressed=false;h.armed=false;h.hand=null;
        this[name+'Status']='none';continue;
      }
      if(h.body===null||!h.hand||h.trigger<=.10)continue;
      const b=h.body,t=b*3;
      if(forces.length<b*6+3||bodyPositions.length<t+3){h.body=null;continue;}
      const p=[bodyPositions[t],bodyPositions[t+1],bodyPositions[t+2]];
      let v=[0,0,0];const prev=this.lastBody.get(name);
      if(prev&&prev.body===b){
        const dt=simTime-prev.simTime;
        if(dt>1e-6&&dt<.05)v=p.map((x,i)=>(x-prev.p[i])/dt);
      }
      this.lastBody.set(name,{body:b,p,simTime});
      const pressure=(Math.max(.3,Math.min(1,h.trigger))-.3)/.7;
      const f=p.map((x,i)=>(this.kp*(h.hand[i]-x)-this.kd*v[i])*pressure);
      const mag=Math.hypot(...f);
      if(!Number.isFinite(mag)||mag<1e-12)continue;
      const scale=Math.min(1,this.maxForce/mag);
      this.peakForce=Math.max(this.peakForce,mag*scale);
      for(let i=0;i<3;i++)forces[b*6+i]+=f[i]*scale;
    }
  }
}
