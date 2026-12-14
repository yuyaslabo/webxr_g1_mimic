import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const id=2167911,other=6060174;
const box=(pos,half)=>({pos,half,quat:[0,0,0,1]});
function setup(geoms,withOther=false){
 const assets=new Map([[id,new FurnitureAsset(id,geoms)]]);
 if(withOther)assets.set(other,new FurnitureAsset(other,[box([0,0,.2],[.45,.45,.2])]));
 const scene=new FurnitureScene(assets);
 scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
 if(withOther)scene.active.set(other,{pos:[6,0,0],quat:[0,0,0,1]});
 const c=new FurnitureController(scene);c.id=id;c.stage='active';c.pair=[[0,0,.75],[0,0,1.2]];
 return {c,scene};
}
const seat=box([0,0,.225],[.6,.45,.225]);
// Ordinary low seat: forward direction is selected, independent of where the
// furniture centre is located relative to the agent.
{
 const {c,scene}=setup([seat]);
 const root=[0,0,.72];
 const xy=c.findExit(root,0)[0];
 assert(xy[0]>.9 && Math.abs(xy[1])<.06,`must prefer +X: ${xy}`);
 assert(scene.outsideClearance(id,xy,c.exitDistance));
 assert.deepEqual(c.findExit(root,0)[0].slice(0,2),c.findExit(root,0)[1].slice(0,2), 'root & head exit XY identical');
 const north=c.findExit(root,Math.PI/2)[0];
 assert(north[1]>.8 && Math.abs(north[0])<.06,`must prefer agent +Y: ${north}`);
}
// A backrest taller than the support surface blocks forward rays even if a
// destination exists on the OTHER SIDE; exits must bend to a side/rear.
{
 const tallBack=box([.52,0,.8],[.08,1.30,.35]); // top 1.15m vs seat 0.45m
 const {c,scene}=setup([seat,tallBack]);
 const root=[0,0,.75],pair=c.findExit(root,0);
 assert(pair,'tall backrest must not prevent a sideways or rear exit');
 const xy=pair[0],angle=Math.atan2(xy[1]-root[1],xy[0]-root[0]);
 assert(Math.abs(angle)>Math.PI/4-.01,`backrest should disallow forward +/-45 deg: ${xy}`);
 assert(scene.outsideClearance(id,xy,c.exitDistance),'side or rear point must be clear of whole footprint');
 // Validated route must never pass THROUGH the higher backrest.
 for(let t=0;t<=1;t+=.0125){
  const x=root[0]+t*(xy[0]-root[0]),y=root[1]+t*(xy[1]-root[1]);
  const [h,occ]=scene.lookupWorld(id,[x,y]);
  assert(!occ || h<.60+1e-5,`ray crosses high backrest: (${x},${y}), surface=${h}`);
 }
}
// Root embedded under the seat: still allow a retreat over the surface it is
// already intersecting; otherwise a fall into furniture yields no exit.
{
 const {c}=setup([seat]);
 assert(c.findExit([0,0,.25],0),'root embedded in seat should still get an exit target');
}
// An explicit selection while Furniture is active must use the most recently
// received agent heading, not the former hard-coded heading=0.
{
 const {c}=setup([seat]);
 c.update([0,0,.72],Math.PI/2,1000);
 assert(c.enter(id));
 assert.equal(c.stage,'exit');
 assert(c.exitPair[0][1]>.8&&Math.abs(c.exitPair[0][0])<.06,
  `manual re-selection must use current +Y heading: ${c.exitPair[0]}`);
}
console.log('PASS Furniture forward-first exit: agent heading, tall backrest side/rear fallback, embedded-root fallback, root/head XY and transfer heading');
