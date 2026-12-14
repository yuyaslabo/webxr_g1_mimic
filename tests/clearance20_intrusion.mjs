import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';
import {SafeTargetPlanner} from '../src/target_navigation.js';
import {PolicyRouter} from '../src/web_runtime.js';

const ida=2167911,idb=6060174;
const box=id=>new FurnitureAsset(id,[{pos:[0,0,.25],half:[.50,.50,.25],quat:[0,0,0,1]}]);
const fs=new FurnitureScene(new Map([[ida,box(ida)],[idb,box(idb)]]));
fs.active.set(ida,{pos:[3,0,0],quat:[0,0,0,1]});
fs.active.set(idb,{pos:[0,0,0],quat:[0,0,0,1]});
const nav=new SafeTargetPlanner(fs);
assert.equal(nav.clearance,.20,'Walking collision clearance must be 0.20m');
const obs=nav.collect(1);
assert(obs.every(o=>Math.abs(o.low[0]-(Math.min(...o.poly.map(p=>p[0]))-.2))<1e-9));
const hmd=nav.hmdRear([0,1],[0,0,0,1]);
assert(hmd&&hmd.poly.length>=3,'HMD rear-disc must remain non-degenerate at 0.20m clearance');

function lockedController(stage){
 const fc=new FurnitureController(fs);
 fc.enter(ida);fc.manualTarget=[2,0];fc.manualFacing=[-1,0];
 fc.stage=stage;
 if(stage==='turn'||stage==='approach')fc.id=ida;
 return fc;
}
// Entering another furniture's actual footprint while locked must override
// any turn/approach phase. Incidental B is active as an EXIT policy immediately;
// the original A lock and the 0.5m white basic target remain intact.
for(const stage of ['pending','turn','approach']){
 const fc=lockedController(stage);
 const active=fc.update([0,0,.25],0,1000,null,false,[2,0]);
 assert(active,`${stage} intrusion should activate Furniture`);
 assert.equal(fc.id,idb,`${stage} switches to incidental B`);
 assert.equal(fc.stage,'exit',`${stage} must enter B's furniture-exit policy`);
 assert.equal(fc.locked,ida,'original selected A is still locked');
 assert.deepEqual(fc.manualTarget,[2,0],'original basic target retained');
 assert(fc.exitPair,`${stage} B exit target exists`);
 const policy=new PolicyRouter();
 assert.equal(policy.choose(.25,active),'furniture','B furniture policy overrides recovery');
 // Exit B and then resume the original A lock. The test root is sufficiently
 // far from both footprints for the independent 0.15m exit clearance.
 assert.equal(fc.update([1.3,0,.55],0,1050,null,false,[2,0]),false);
 assert.equal(fc.stage,'pending');assert.equal(fc.id,null);assert.equal(fc.locked,ida);
 assert.deepEqual(fc.manualTarget,[2,0]);
 assert.equal(policy.choose(.35,false),'recovery','falls back to recovery if still down');
 assert.equal(policy.choose(.75,false),'recovery','recovery persists until standing steps');
}
// Entering the selected A directly skips the preparatory turn phase.
const direct=lockedController('pending');
assert(direct.update([3,0,.25],0,1000,null,false,[2,0]));
assert.equal(direct.id,ida);assert.equal(direct.stage,'active');
assert.equal(direct.manualTarget,null,'selected A consumes its manual basic target');
// Merely entering the expanded 0.20m safety shell of B is not a real
// root penetration and must not hijack the manual lock to A.
const near=lockedController('turn');
assert.equal(near.update([.78,0,.8],0,1000,null,true,[2,0]),false);
assert.equal(near.id,ida);assert.equal(near.stage,'turn');
console.log('PASS: 0.20m Walking clearance/HMD rear, incidental B intrusion in pending/turn/approach, exit and A lock restoration, recovery priority, near miss ignored');
