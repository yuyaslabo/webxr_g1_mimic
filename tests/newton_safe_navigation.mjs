import assert from 'node:assert/strict';
import {SafeTargetPlanner} from '../src/target_navigation.js';
function mockScene(half=[.4,.4,.3],pos=[1.5,0,0],rot=[0,0,0,1]){
 const poses=new Map([[42,{pos,quat:rot}]]);
 const asset={geoms:[{pos:[0,0,0],half,quat:[0,0,0,1]}]};
 return {active:poses,assets:new Map([[42,asset]]),offsetZ:.02,get(id){return id===42?{q:rot,pose:{pos},asset}:null;}};
}
const close=(a,b,eps=1e-5)=>Math.abs(a-b)<eps;
// Newton amp_g1_vam_env.yaml overrides.
const plain=new SafeTargetPlanner({active:new Map(),get(){return null;}});
assert.equal(plain.radius,1.2);assert.equal(plain.directRadius,2);
let a=plain.resolve([0,0,.8],[3,0],null,true,null,1);
assert(close(a[0],2)&&close(a[1],0),'unobstructed 2m LOS lookahead');
assert.equal(plain.mode,'DIRECT');
// Height gating: furniture below root cannot block a high-altitude walker.
const scene=mockScene(),p=new SafeTargetPlanner(scene);
a=p.resolve([0,0,3],[3,0],null,true,null,1);
assert(close(a[0],2),'height gating');
// Clearance violation must exit OUTWARD without making a fictional safe route.
const esc=new SafeTargetPlanner(scene);
a=esc.resolve([.95,0,.8],[-.5,0],null,true,null,1);
assert.equal(esc.mode,'CLEARANCE ESCAPE');
assert(a[0]<.75,`escape must command outward, got ${a}`);
// Never route a root from inside the solid through the furniture.
const inside=new SafeTargetPlanner(scene);
a=inside.resolve([1.5,0,.8],[-.5,0],null,true,null,1);
assert.equal(inside.mode,'ROOT FALLBACK');
assert(close(a[0],1.5)&&close(a[1],0),'inside solid -> root, not fictional route');
// Return the nearest visible grid candidate around a compact box.
const block=new SafeTargetPlanner(scene);
a=block.resolve([0,0,.8],[3,0],null,true,null,1);
assert(['GRID','NEAR DIRECT','ROOT FALLBACK'].includes(block.mode),'blocked target uses local navigation');
assert(!close(a[0],2),'blocked straight route not allowed');
// Rescue timer only activates for a genuinely stalled root, behind a wall.
const wide=new SafeTargetPlanner(mockScene([.15,1.5,.4],[1,0,0]));
let first=wide.resolve([0,0,.8],[3,0],null,true,null,1);
let second=wide.resolve([0,0,.8],[3,0],null,true,null,2.6);
assert(wide.rescue?.active,'Newton stall timer engages rescue at 1.5s');
assert.equal(wide.mode,'RESCUE WALL',`expected wide-wall route; got ${wide.mode}`);
assert(Math.abs(wide.routeCache.point[1])>.55,'lateral wall-follow raw waypoint');
assert(Math.abs(second[1])>0,'smoothed wall-follow begins moving laterally');
// Change in desired goal >.35m should reset the inactive timer.
const stall=new SafeTargetPlanner(mockScene([.15,1.5,.4],[1,0,0]));
stall.resolve([0,0,.8],[3,0],null,true,null,1);
stall.resolve([0,0,.8],[3,.5],null,true,null,1.8);
assert(stall.rescue&&!stall.rescue.active,'goal relocation resets inactive rescue');
// Rear half-disc disabled while target frozen.
const player=[0,0],hmdQ=[0,0,0,1];
const rear=new SafeTargetPlanner({active:new Map(),assets:new Map(),get(){return null;}});
rear.resolve([-1,0,.8],[-.05,0],player,true,hmdQ,1);
assert(rear.obstacleCount===1,'HMD rear semicircle present while live');
const frozen=new SafeTargetPlanner({active:new Map(),assets:new Map(),get(){return null;}});
frozen.resolve([-1,0,.8],[-.05,0],player,false,hmdQ,1);
assert(frozen.obstacleCount===0,'no HMD rear semicircle while target frozen');
// Yaw-rotated compound OBB should also block routing.
const theta=Math.PI/4,rot=[0,0,Math.sin(theta/2),Math.cos(theta/2)];
const rotated=new SafeTargetPlanner(mockScene([.7,.2,.4],[1,0,0],rot));
a=rotated.resolve([0,0,.8],[2,0],null,true,null,1);
assert(rotated.obstacleCount>0&&!close(a[0],2),'rotated furniture geometry blocks target');
console.log('PASS safe-navigation 10 checks: direct, vertical, clearance escape, solid interior, grid, rescue, goal-reset, HMD rear, frozen, rotation');
// White target: Newton contracts forward placement instead of entering furniture.
const white=new SafeTargetPlanner(mockScene([.12,.20,.4],[.65,0,0]));
const adjusted=white.adjustBasicTarget([0,0],[0,0,.8],[.5,0],[1,0],[0,0,0,1],false,1);
assert(adjusted[0]>=.30&&adjusted[0]<.5&&Math.abs(adjusted[1])<1e-6,`with 0.20m clearance, the white basic goal contracts along the unobstructed forward ray: ${adjusted}`);
// All candidate points blocked: no fake "safe" white point is invented.
const surrounded=new SafeTargetPlanner(mockScene([2,2,.4],[0,0,0]));
const unchanged=surrounded.adjustBasicTarget([0,0],[0,0,.8],[.5,0],[1,0],[0,0,0,1],false,1);
assert(close(unchanged[0],.5),'white fallback retains nominal when no valid point');
// Tilted furniture must still block the walking planner (unlike Furniture policy get()).
const tilt=Math.PI/5,tiltRot=[Math.sin(tilt/2),0,0,Math.cos(tilt/2)];
const tiltedScene=mockScene([.4,.4,.4],[1.2,0,0],tiltRot);tiltedScene.get=()=>null;
const tilted=new SafeTargetPlanner(tiltedScene);
const tiltedResult=tilted.resolve([0,0,.8],[2,0],null,true,null,1);
assert(tilted.obstacleCount===1&&tilted.mode!=='DIRECT','tilted registered furniture counts as collision for walking');
// Freeze/unfreeze clears rescue and smoothing state, preventing stale wall modes.
wide.resolve([0,0,.8],[3,0],null,false,null,3.0);
assert(wide.rescue&&!wide.rescue.active,'freeze state change clears active rescue');
console.log('PASS extended navigation tests: HMD white contraction, blocked white, tilted furniture, mode-change reset');
