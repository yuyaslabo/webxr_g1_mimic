import assert from 'node:assert/strict';
import { FurnitureAsset, FurnitureScene } from '../src/furniture_assets.js';
import { FurnitureController } from '../src/furniture_controller.js';
import { SafeTargetPlanner } from '../src/target_navigation.js';

const box=(pos,half)=>({pos,half,quat:[0,0,0,1]});
const id=2167911;
function furniture(){
 const scene=new FurnitureScene(new Map([[id,new FurnitureAsset(id,[box([0,0,.225],[.6,.45,.225])])]]));
 scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
 const ctrl=new FurnitureController(scene);
 ctrl.id=id;ctrl.stage='exit';ctrl.exitPair=[[1.2,0,.75],[1.2,0,1.2]];
 return ctrl;
}
{
 const c=furniture();
 assert.equal(c.exitExtraDistance,1.0,'retreat fallback extension 1.0m');
 let requested=null;
 c.findExit=(root,heading,minDist,extra=0)=>{
  requested={minDist,extra};
  return [[root[0]+minDist,root[1],.75],[root[0]+minDist,root[1],1.2]];
 };
 c.update([0,0,.7],0,1000);
 c.update([0,0,.7],0,2050);
 assert(requested,'stalled exit should search for farther target');
 assert(Math.abs(requested.minDist-2.20)<1e-6,`expected original waypoint (1.20m) + 1.0m = 2.20m, got ${requested.minDist}`);
 assert.equal(requested.extra,0,'distance extension must not accidentally impose extra 1.0m solid clearance');
 // The target must NOT jump on the exact stall tick.
 assert(Math.abs(c.exitPair[0][0]-1.20)<1e-6,'stall tick must keep the currently displayed waypoint');
 assert.equal(c._exitTargetMotion.to[0][0],2.20,'new +1m target is scheduled');
 c.update([0,0,.7],0,2450);
 assert(Math.abs(c.exitPair[0][0]-1.70)<1e-6,'root interpolates halfway through 0.8s ease');
 assert(Math.abs(c.exitPair[1][0]-1.70)<1e-6,'head must smoothly follow the same XY');
 c.update([0,0,.7],0,2850);
 assert(Math.abs(c.exitPair[0][0]-2.20)<1e-6,'first extension reaches its final waypoint');
 assert.equal(c._exitTargetMotion,null,'completed interpolation clears the transition');
 // A second stalled interval adds exactly another metre to both targets.
 c.update([0,0,.7],0,3150);
 assert(Math.abs(requested.minDist-3.20)<1e-6,'second exit stall extends +1.0m again');
 assert(Math.abs(c.exitPair[0][0]-2.20)<1e-6,'second stall must not teleport root');
 c.update([0,0,.7],0,3550);
 assert(Math.abs(c.exitPair[0][0]-2.70)<1e-6);
 assert(Math.abs(c.exitPair[1][0]-2.70)<1e-6,'head XY matches smoothed root XY');
 c.update([0,0,.7],0,3950);
 assert(Math.abs(c.exitPair[0][0]-3.20)<1e-6);
 // When the farther point is unavailable, preserve the last safe target.
 c.findExit=()=>null;
 c.update([0,0,.7],0,4250);
 assert(Math.abs(c.exitPair[0][0]-3.20)<1e-6,'failed farther search must preserve retreat target');
}
function mockScene(boxes){
 const active=new Map(),assets=new Map();
 boxes.forEach(([id,pos,half])=>{
  active.set(id,{pos,quat:[0,0,0,1]});
  assets.set(id,{geoms:[box([0,0,0],half)]});
 });
 return {active,assets,offsetZ:.02};
}
{
 // There is one near wall and a second far wall: local 2m LOS may clear
 // after navigating around the first, but the desired full route is blocked.
 const p=new SafeTargetPlanner(mockScene([[1,[1,0,0],[.15,1.5,.4]],[2,[3.8,0,0],[.15,.9,.4]]]));
 p.resolve([0,0,.8],[5,0],null,true,null,1);
 p.resolve([0,0,.8],[5,0],null,true,null,2.6);
 assert(p.rescue?.active,'rescue activation after genuine stall');
 // Simulate recovery of local line-of-sight while still blocked farther out.
 p.routeCache={at:2.6,root:[0,2.5],want:[5,0],point:[.6,2.2],mode:'RESCUE CORNER'};
 const q=[0,2.5,.8],goal=[5,0];
 const out=p.resolve(q,goal,null,true,null,2.35);
 assert(p.rescue?.active,'rescue should NOT reset on locally clear 2m segment if full path remains obstructed');
 assert(Math.hypot(out[0]-q[0],out[1]-q[1])>.35,`rescue target must not snap back to feet: ${out}`);
}
{
 // Replanner can briefly fail near a convex corner. Preserve the previous
 // safely reachable waypoint rather than replacing it with near-root GRID.
 const p=new SafeTargetPlanner(mockScene([[1,[1,0,0],[.15,1.5,.4]]]));
 const center=[0,0];const goal=[3,0];
 p.resolve([0,0,.8],goal,null,true,null,1);
 p.resolve([0,0,.8],goal,null,true,null,2.6);
 assert(p.rescue?.active);
 const c=p.routeCache.point.slice();
 assert(Math.hypot(...c)>.45);
 p.wideWall=()=>null;p.cornerRoute=()=>null; // inject intermittent route failure
 const next=p.resolve([0,0,.8],goal,null,true,null,3.1);
 assert(p.rescue?.active);
 assert(/^RESCUE/.test(p.mode),`cached rescue should win over temporary GRID: ${p.mode}`);
 assert(Math.hypot(next[0],next[1])>=.45,`do not collapse rescue target to feet: ${next}`);
}
{
 // Release the rescue latch only after the FULL desired route is clear.
 const p=new SafeTargetPlanner(mockScene([[1,[1,0,0],[.15,1.5,.4]]]));
 p.resolve([0,0,.8],[3,0],null,true,null,1);
 p.resolve([0,0,.8],[3,0],null,true,null,2.6);
 assert(p.rescue?.active);
 p.resolve([0,2.5,.8],[3,2.5],null,true,null,2.35);
 assert.equal(p.rescue,null,'full clear path releases rescue');
 assert.equal(p.mode,'DIRECT','restores normal longer-lookahead mode');
}
console.log('PASS smoothed furniture fallback +1.0m per stall and rescue persistence/regression');
