import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';
const close=(v,w,err=1e-5)=>assert(Math.abs(v-w)<err,`expected ${v} ~= ${w}`);
const id=2167911;
const asset=new FurnitureAsset(id,[{pos:[0,0,.25],half:[.5,.5,.25],quat:[0,0,0,1]}]);
const scene=new FurnitureScene(new Map([[id,asset]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const fc=new FurnitureController(scene);
// Newton 0.025m occupancy for both proximity and backing, not sparse display data.
assert(asset.occupiedXY.length>=asset.surface.length);
const near=scene.nearestOccupied(id,[-.8,0]);
close(near.dist,.3,.035);
// Manual virtual HMD target is nominal 0.50m out from the selected surface.
const hit=fc.enterPointed([-2,0,.9],[1,0,0]);
assert.equal(hit,true);
assert.equal(fc.stage,'pending');
close(Math.hypot(fc.manualTarget[0]+.5,fc.manualTarget[1]),.5,.035);
const basic=fc.manualTarget.slice();
// No TURN until <=0.3m from white BASIC target, even if already <=0.9m from furniture.
assert.equal(fc.update([-1.6,0,.8],0,1000,[-2,0,.8],true,basic),false);
assert.equal(fc.stage,'pending');
assert.equal(fc.walkingOverride,null);
// When TURN starts, actor position aims at the frozen WHITE basic goal, NOT at Root.
assert.equal(fc.update([-1.02,0,.8],0,1050,[-2,0,.8],true,basic),false);
assert.equal(fc.stage,'turn');
assert(fc.walkingOverride);
close(fc.walkingOverride.target[0],basic[0]);close(fc.walkingOverride.target[1],basic[1]);
close(fc.walkingOverride.localTarget[0],basic[0]-(-1.02));
close(fc.walkingOverride.localTarget[1],basic[1]);
close(fc.walkingOverride.localFacing[0],-1);
close(fc.walkingOverride.localFacing[1],0);
// After turning backward, keep 10cm separation to the OCCUPIED furniture cells,
// and report a local target equivalent to Newton's heading-local injection.
assert.equal(fc.update([-1.02,0,.8],Math.PI,1100,[-2,0,.8],true,basic),false);
assert.equal(fc.stage,'approach');
const cmd=fc.walkingOverride;
assert(cmd);
const near2=scene.nearestOccupied(id,[-1.02,0]);
close(Math.hypot(cmd.target[0]+1.02,cmd.target[1]),near2.dist-fc.approachDistance,.035);
close(cmd.localTarget[0],-(near2.dist-fc.approachDistance),.035);
close(cmd.localFacing[0],1);
// Newton does not enter Furniture until <= switch distance.
assert.equal(fc.update([-.66,0,.8],Math.PI,1150,[-2,0,.8],true,basic),true);
assert.equal(fc.stage,'active');
assert.equal(fc.walkingOverride,null);
// Recovery gating: a manual entry within range must NOT jump to Furniture
// while canTurn=false; body penetration is the exception.
const fc2=new FurnitureController(scene);
fc2.locked=id;fc2.manualTarget=[-.75,0];fc2.stage='pending';
assert.equal(fc2.update([-.76,0,.8],Math.PI,1200,[-2,0,.8],false,[-.75,0]),false);
assert.equal(fc2.stage,'pending');
// Body intrusion takes precedence over an unfinished turn (Newton inside branch).
const fc3=new FurnitureController(scene);
fc3.stage='turn';fc3.id=id;
assert.equal(fc3.update([0,0,.5],0,1300,[-2,0,.8],false,[0,0]),true);
assert.equal(fc3.stage,'active');
assert.equal(fc3.walkingOverride,null);
console.log('PASS Web approach sequence (white position during TURN): nominal 0.50m manual basic, 0.30m gate, occupied cell nearest, turn->backward, raw local 4D, 0.45m switch, recovery hold.');
