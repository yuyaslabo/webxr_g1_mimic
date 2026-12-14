import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';
import {OfflineFurnitureDemo} from '../src/offline_demo.js';

const ids=[2167911,6060174,8202306,8303019];
const makeAsset=id=>new FurnitureAsset(id,[{pos:[0,0,.28],half:[.62,.42,.28],quat:[0,0,0,1]}]);
const assets=new Map(ids.map(id=>[id,makeAsset(id)]));
const scene=new FurnitureScene(assets);
const controller=new FurnitureController(scene);
const assigned=[];
let seed=891234;
const random=()=>{seed=(seed*1664525+1013904223)>>>0;return seed/0x100000000;};
const demo=new OfflineFurnitureDemo({scene,controller,random,onTarget:(...args)=>assigned.push(args)});
let t=1000;
assert.equal(demo.update([0,0,.8],t,false),'started');
assert.equal(demo.active,true);
assert.equal(demo.placed,4);
assert.equal(scene.active.size,4);
assert.equal(controller.stage,'pending');
assert.equal(controller.locked,demo.selected);
assert(controller.manualTarget,'must supply actual white approach target');
assert(assigned.length>0);
assert.equal(demo.spacing,3);
assert.equal(demo.holdSeconds,15);
for(const [id,pose] of scene.active){
 const a=assets.get(id);
 const hx=(a.nx-1)*a.resolution/2,hy=(a.ny-1)*a.resolution/2;
 const centerLocal=[a.origin[0]+hx,a.origin[1]+hy,0];
 const q=pose.quat;
 const cy=q[3]*q[3]+q[2]*q[2]-q[0]*q[0]-q[1]*q[1];
 const sy=2*(q[2]*q[3]+q[0]*q[1]);
 const center=[pose.pos[0]+cy*centerLocal[0]-sy*centerLocal[1],
               pose.pos[1]+sy*centerLocal[0]+cy*centerLocal[1]];
 for(const v of center){assert(Math.abs(v/3-Math.round(v/3))<1e-6,'lattice centers must be multiples of 3 m');}
 assert(Math.hypot(...center)>2,'no demo object in robot initial spawn area');
 assert(Math.abs(pose.pos[2]+a.bottom+scene.offsetZ)<1e-8,'furniture base aligned with floor');
}
const first=demo.selected;
assert.equal(demo.policyStartedAt,null);
assert.equal(demo.holdSeconds,15);
// A root that gets onto the furniture BEFORE its policy starts does not
// start the timer anymore. Conversely, the policy may start before any entry.
const center=scene.worldXY(scene.get(first),[0,0]);
assert(scene.lookupWorld(first,center)[1]);
demo.update([center[0],center[1],.4],t+1000,false);
assert.equal(demo.policyStartedAt,null,'mere Root footprint entry must not start countdown');
assert.equal(demo.selected,first);
// An incidental activation of another furniture also must not start timer.
const incidental=ids.find(id=>id!==first);
controller.stage='active';controller.id=incidental;
demo.update([0,0,.8],t+2000,false);
assert.equal(demo.policyStartedAt,null,'only matching selected Furniture policy can start timer');
// Start while outside XY footprint: this must be enough.
controller.stage='active';controller.id=first;
controller.pair=[[0,0,.75],[0,0,1.20]];
const policyStart=t+3000;
demo.update([0,0,.8],policyStart,false);
assert.equal(demo.policyStartedAt,policyStart);
assert.equal(demo.phase,'Furniture timer');
assert.equal(demo.remaining,'15.0s');
// Changing the UI duration mid-countdown must apply without resetting it.
demo.holdSeconds=18;
demo.update([0,0,.8],policyStart+14999,false);
assert.equal(demo.selected,first,'changing 15 -> 18 must continue timer');
assert.equal(demo.remaining,'3.0s');
demo.update([0,0,.8],policyStart+17999,false);
assert.equal(demo.selected,first,'target must remain selected until adjusted duration');
demo.update([0,0,.8],policyStart+18000,false);
assert.notEqual(demo.selected,first,'on policy-start +18s select another furniture');
assert.equal(controller.locked,demo.selected);
assert.equal(controller.stage,'exit','active Furniture must exit before entering next selection');
assert.equal(controller.id,first,'keep previous Furniture policy active during exit');
assert.equal(demo.policyStartedAt,null);
assert.equal(demo.remaining,'—');
assert.equal(demo.update([0,0,.8],t+27000,true),'stopped');
assert.equal(demo.active,false);
assert.equal(scene.active.size,0,'live Bridge should discard demonstration positions');
assert.equal(controller.locked,null);
assert.equal(demo.update([0,0,.8],t+28000,true),null);
assert.equal(scene.active.size,0);
assert.equal(demo.update([0,0,.8],t+30000,false),'started','disconnect reactivates demo');
assert.equal(scene.active.size,4);
// A manual reset is allowed without relocating the objects.
const selectedBeforeReset=demo.selected;
controller.reset();demo.robotReset([0,0,.8],t+30100);
assert.equal(scene.active.size,4);
assert(controller.locked!==null);
// Optional GUI opt-out.
demo.enabled=false;
assert.equal(demo.update([0,0,.8],t+31000,false),'stopped');
assert.equal(scene.active.size,0);
assert.equal(demo.phase,'Disabled');
// Empty project still loads: no fake substitute furniture.
const empty=new FurnitureScene(new Map());
const emptyDemo=new OfflineFurnitureDemo({scene:empty,controller:new FurnitureController(empty)});
emptyDemo.update([0,0,.8],1000,false);
assert.equal(emptyDemo.placed,0);
assert.equal(emptyDemo.selected,null);
assert.equal(emptyDemo.phase,'No furniture XML');
console.log('PASS: offline demo grid placement, 15s policy-start countdown, adjustable time, transfer, reconnect, reset, empty assets');
