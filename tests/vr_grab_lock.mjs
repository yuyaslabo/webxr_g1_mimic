import assert from 'node:assert/strict';
import {VRDirectGrab} from '../src/vr_direct_grab.js';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const bmap=Array.from({length:31},(_,i)=>i);
const cpMap={0:0,1:15,2:16,3:30};
const positions=new Float64Array(31*3);
const grip=new VRDirectGrab();
// Safety: receiving a held trigger when VRH1 starts must not inject force.
assert.equal(grip.updateHand('left',1,[.1,0,0],100,positions,bmap,cpMap),undefined);
assert.equal(grip.hands.left.body,null);
grip.updateHand('left',0,[.1,0,0],110,positions,bmap,cpMap);
assert.equal(grip.updateHand('left',1,[.1,0,0],120,positions,bmap,cpMap),0);
const force=new Float64Array(31*6);
grip.applyForces(force,positions,0,130);
assert(force[0]>0 && force[0]<200,'press-to-grab must generate linear x-force');
assert(force.slice(3,6).every(v=>v===0),'no torque when dragging by COM');
assert(grip.peakForce>0);
// Trigger release removes force immediately.
assert.equal(grip.updateHand('left',0,[.1,0,0],140,positions,bmap,cpMap),null);
force.fill(0);grip.applyForces(force,positions,1/240,150);
assert(force.every(x=>x===0),'no post-release force tail');
// Out-of-range press cannot attach.
grip.updateHand('right',0,[1.5,0,0],160,positions,bmap,cpMap);
assert.equal(grip.updateHand('right',1,[1.5,0,0],170,positions,bmap,cpMap),null);
assert.equal(grip.hands.right.body,null);
// Timeout cuts a held grab even if no explicit zero packet arrives.
grip.updateHand('left',1,[.1,0,0],200,positions,bmap,cpMap); // left armed by release
force.fill(0);grip.applyForces(force,positions,2/240,400);
assert.equal(grip.hands.left.body,null);
assert(force.every(x=>x===0));

const id=2167911;
const asset=new FurnitureAsset(id,[{pos:[0,0,.25],half:[.5,.5,.25],quat:[0,0,0,1]}]);
const scene=new FurnitureScene(new Map([[id,asset]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const control=new FurnitureController(scene);
const hand=[-2,0,.8],direction=[1,0,-.05];
// Earlier code searched asset.surface only, which is sparsified for large furniture.
const priorSurface=asset.surface;
asset.surface=[];
const selected=control.projectedPoint(hand,direction);
assert.equal(selected?.id,id,'full 0.025m occupancy, not sparse pool, is used for pointing');
asset.surface=priorSurface;
assert.equal(control.enterPointed(hand,direction),true,'pointed furniture can lock');
assert.equal(control.locked,id);
assert.equal(control.stage,'pending');
assert(control.manualTarget && scene.outsideClearance(id,control.manualTarget,.10),'target safely outside furniture');
assert.equal(control.update([-3,0,.8],0,1000,[-3,0,.8]),false,'policy remains walking while far');
assert.equal(control.stage,'pending');
assert.equal(control.walkingOverride,null,'Newton uses frozen white basic target before the 0.30m entry gate');
assert(control.status().includes('ENTRY LOCK'));
// Once near furniture, turn/approach becomes eligible, without an HMD move.
control.update([-.72,0,.8],0,1050,[-3,0,.8],true,control.manualTarget);
assert(['turn','approach'].includes(control.stage),`expected turn or approach, got ${control.stage}`);
// A genuine Furniture entry consumes the one-off walking lock. Ordinary stall
// exit must not turn into an accidental reapproach.
control.stage='approach';control.id=id;control.pair=null;
control.update([-.65,0,.8],Math.PI,1100,[-3,0,.8]);
assert.equal(control.stage,'active');
assert.equal(control.manualTarget,null);
control.requestExit([0,0,.55],Math.PI);
control.update([-.9,0,.8],Math.PI,1200,[-3,0,.8]);
assert.equal(control.stage,'idle','manual cancel exits without rearming the lock');
// A deliberate new pointing gesture during Furniture should transfer the lock.
control.stage='active';control.id=id;control.pair=[[0,0,.75],[0,0,1.2]];control.lastRoot=[0,0,.75];
assert.equal(control.enterPointed(hand,direction),true);
assert.equal(control.stage,'exit');
control.update([-.9,0,.8],Math.PI,1300,[-3,0,.8]);
assert.equal(control.stage,'pending','explicit reapproach is retained across exit');
assert.equal(control.locked,id);
// But a downward cancel clears pending manual lock.
assert.equal(control.requestExit([-.9,0,.8],Math.PI),true);
assert.equal(control.stage,'idle');
console.log('PASS: release-armed direct grab, force/timeout, dense pointing, Newton pending basic target and walking approach.');
