// Browser-side MimicKit three-policy runtime and shared math.
// Physics and 237-dimensional character observation stay in main.js.
export const clamp = (x,lo,hi)=>Math.max(lo,Math.min(hi,x));
export const vecLen = v=>Math.hypot(...v);
export function norm(v){const d=Math.max(vecLen(v),1e-12);return v.map(x=>x/d);}
export function quatRotate(q,v){
 const [x,y,z,w]=q,[a,b,c]=v;
 const tx=2*(y*c-z*b),ty=2*(z*a-x*c),tz=2*(x*b-y*a);
 return [a+w*tx+y*tz-z*ty,b+w*ty+z*tx-x*tz,c+w*tz+x*ty-y*tx];
}
export function quatConj(q){return [-q[0],-q[1],-q[2],q[3]];}
export function heading(q){const f=quatRotate(q,[1,0,0]);return Math.atan2(f[1],f[0]);}
export function headingLocal(q,v){const a=heading(q),c=Math.cos(a),s=Math.sin(a);return [c*v[0]+s*v[1],-s*v[0]+c*v[1],v[2]||0];}
const randNormal=()=>Math.sqrt(-2*Math.log(Math.max(1e-12,Math.random())))*Math.cos(2*Math.PI*Math.random());
export class PolicyRouter{
 constructor(cfg={}){
  this.fall=cfg.recovery_fall_height??0.50;
  this.stand=cfg.recovery_stand_height??0.65;
  this.standSteps=cfg.recovery_stand_steps??10;
  this.noiseEnabled=cfg.action_noise_enabled??true;
  this.noiseStd=cfg.action_noise_std??0.0025;
  this.noiseMs=cfg.action_noise_correlation_ms??180;
  this.noiseFrequency=cfg.action_noise_control_freq??30;
  this.aStd=new Array(29).fill(1);
  this.reset();
 }
 reset(){this.recovering=false;this.standing=0;this.state=new Float64Array(29);this.mode='walking';}
 resetNoise(){this.state.fill(0);}
 choose(rootZ,furnitureActive){
  // Exactly as inference_agent._decide_action: furniture overrides recovery;
  // while furniture is active recovery is cleared rather than queued.
  const was=this.recovering;
  this.recovering=(this.recovering||rootZ<this.fall)&&!furnitureActive;
  this.standing=this.recovering&&rootZ>=this.stand?this.standing+1:0;
  if(this.standing>=this.standSteps)this.recovering=false;
  this.mode=furnitureActive?'furniture':this.recovering?'recovery':'walking';
  if(was!==this.recovering)console.log(`[Policy] ${this.mode} root_z=${rootZ.toFixed(3)}`);
  return this.mode;
 }
 applyOu(unnormalizedAction, stdOverride=undefined){
  const out=Float32Array.from(unnormalizedAction);
  const std=stdOverride===undefined?this.noiseStd:stdOverride;
  if(!this.noiseEnabled||std<=0)return out;
  const tau=this.noiseMs/1000,dt=1/this.noiseFrequency;
  const rho=tau>0?Math.exp(-dt/tau):0;
  const sigma=std*Math.sqrt(1-rho*rho);
  for(let i=0;i<29;i++){
   this.state[i]=rho*this.state[i]+sigma*randNormal();
   // Python adds OU noise BEFORE _a_norm.unnormalize(); exporter already bakes action unnormalization.
   out[i]+=this.state[i]*this.aStd[i];
  }
  return out;
 }
}

// Headless validation: browser model data may be absent during imported metadata checks.
export function assertPolicyMetadata(metadata){
 const expect={walking:241,recovery:237,furniture:292};
 for(const [p,n] of Object.entries(expect)){
  const m=metadata[p];if(!m||m.obs_dim!==n||m.act_dim!==29||m.character_obs_dim!==237)
   throw Error(`${p} model metadata invalid: expected ${n}D -> 29D and character 237D`);
 }
 const j=JSON.stringify(metadata.walking.key_body_ids);
 for(const [name,m] of Object.entries(metadata)){
  if(JSON.stringify(m.key_body_ids)!==j||m.global_obs!==false)throw Error(`Mismatching ${name} observation skeleton metadata`);
 }
 const f=metadata.furniture;
 if(f.heightmap_frame!=='heading_local_xy'||f.heightmap_flatten_order!=='y_major_x_fastest'||f.heightmap_value!=='absolute_world_z_meters')
  throw Error('Furniture heightmap frame/layout mismatch');
 if(f.observation_layout!=='char237_root_error_xyz3_head_error_xyz3_heightmap49')throw Error('Furniture observation layout mismatch');
 return true;
}
