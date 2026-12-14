import assert from 'node:assert/strict';
import {SafeTargetPlanner} from '../src/target_navigation.js';
import {FurnitureAsset, FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const pos=(x,y)=>[x,y,.8];
function scene(items){
 const active=new Map(),assets=new Map();
 for(const [id,center,half] of items){
  active.set(id,{pos:center,quat:[0,0,0,1]});
  assets.set(id,{geoms:[{pos:[0,0,0],half,quat:[0,0,0,1]}]});
 }
 return {active,assets,offsetZ:.02};
}
const box=scene([[42,[0,0,0],[.4,.4,.3]]]);
const at=(p,goal)=>{
 const planner=new SafeTargetPlanner(box);
 return {planner,result:planner.resolve(p,goal,null,true,null,1)};
};
{
 // A root inside a *clearance* shell has a physically unobstructed outward
 // ray. It must use the ray, not invent a pointless lateral detour.
 const {planner,result}=at(pos(.55,0),pos(3,0));
 assert.equal(planner.mode,'CLEARANCE ESCAPE');
 assert(result[0]>1.5&&Math.abs(result[1])<1e-6);
}
{
 // Opposite direction crosses a box. Old code had NO reachable grid node,
 // so it locked the green target to the root. Nudge 40cm OUT instead.
 const {planner,result}=at(pos(.55,0),pos(-3,0));
 assert.equal(planner.mode,'NEAR ESCAPE');
 assert(Math.abs(result[0]-.95)<1e-6 && Math.abs(result[1])<1e-6);
 assert(Math.abs(Math.hypot(result[0]-.55,result[1])-.40)<1e-6);
 // The same stalled pose continues to command a real outward step rather
 // than reverting to the root when Rescue's route graph cannot find a path.
 const stalled=planner.resolve(pos(.55,0),pos(-3,0),null,true,null,2.6);
 assert.equal(planner.mode,'NEAR ESCAPE');
 assert(Math.hypot(stalled[0]-.55,stalled[1])>=.399);
}
{
 // General free-space walking still proceeds directly 2m ahead.
 const {planner,result}=at(pos(1,0),pos(4,0));
 assert.equal(planner.mode,'DIRECT');
 assert(Math.abs(result[0]-3)<1e-6);
}
{
 // A root inside solid furniture must NOT be given a fictional escape route.
 const {planner,result}=at(pos(.10,0),pos(-3,0));
 assert.equal(planner.mode,'ROOT FALLBACK');
 assert.deepEqual(result,[.10,0]);
}
{
 // A real wall blocks the straight path, so full-clear direct priority
 // must not falsely override collision avoidance.
 const p=new SafeTargetPlanner(scene([[45,[1.5,0,0],[.2,.8,.4]]]));
 p.resolve(pos(0,0),pos(3,0),null,true,null,1);
 assert.notEqual(p.mode,'DIRECT');
}
{
 // Cached detour must immediately yield to a truly clear full direct path.
 const p=new SafeTargetPlanner(scene([[45,[1.5,0,0],[.2,.8,.4]]]));
 p.resolve(pos(0,0),pos(3,0),null,true,null,1);
 p.resolve(pos(0,0),pos(3,0),null,true,null,2.6);
 assert(p.rescue?.active);
 const forward=p.resolve(pos(0,2),pos(3,2),null,true,null,3.0);
 assert.equal(p.mode,'DIRECT');
 assert.equal(p.rescue,null);
 assert(forward[0]>1.5&&forward[1]>1.9,`restored straight path must override stale lateral smoothing: ${forward}`);
}
{
 // Existing exit stall fallback is shorter, but still a distance extension.
 const id=2167911;
 const fscene=new FurnitureScene(new Map([[id,new FurnitureAsset(id,[{pos:[0,0,.225],half:[.6,.45,.225],quat:[0,0,0,1]}])]]));
 fscene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
 const ctrl=new FurnitureController(fscene);
 assert.equal(ctrl.exitExtraDistance,1.0);
 ctrl.id=id;ctrl.stage='exit';ctrl.exitPair=[[1.2,0,.75],[1.2,0,1.2]];
 let request=0;
 ctrl.findExit=(root,heading,minDist)=>{request=minDist;return [[minDist,0,.75],[minDist,0,1.2]];};
 ctrl.update([0,0,.7],0,1000);ctrl.update([0,0,.7],0,2050);
 assert(Math.abs(request-2.20)<1e-6);
}
console.log('PASS direct path precedence, partial .40m shell escape, solid-interior protection, blocker retention, stale rescue reset and +1.0m furniture exit');
