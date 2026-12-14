import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const id=2167911;
const asset=new FurnitureAsset(id,[{pos:[0,0,.25],half:[.5,.5,.25],quat:[0,0,0,1]}]);
const scene=new FurnitureScene(new Map([[id,asset]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const fc=new FurnitureController(scene);
const eps=1e-7;
const eq=(actual,expected)=>assert(Math.abs(actual-expected)<eps,`expected ${actual} ~= ${expected}`);

// At the gate, TURN points the walking position observation toward the
// visible WHITE target, retaining the Newton furniture-away facing command.
const white=[-1.1,.15],root=[-1.02,.04,.8];
fc.locked=id;fc.manualTarget=white.slice();fc.stage='pending';
assert.equal(fc.update(root,0,1000,[-2,0,.8],true,white),false);
assert.equal(fc.stage,'turn');
assert.deepEqual(fc.walkingOverride.target,white);
eq(fc.walkingOverride.localTarget[0],white[0]-root[0]);
eq(fc.walkingOverride.localTarget[1],white[1]-root[1]);
assert(fc.walkingOverride.facing[0]<-.99,'turn facing should still point away from furniture');

// When the Root rotates, the global target remains white but the raw
// location observation is re-expressed in heading-local coordinates.
const yaw=Math.PI/2;
assert.equal(fc.update(root,yaw,1033,[-2,0,.8],true,white),false);
assert.equal(fc.stage,'turn');
assert.deepEqual(fc.walkingOverride.target,white);
const dx=white[0]-root[0],dy=white[1]-root[1];
eq(fc.walkingOverride.localTarget[0],dy);
eq(fc.walkingOverride.localTarget[1],-dx);

// A 40-degree turn completion still switches to the original BACKWARD
// goal toward the nearest occupied furniture cell, not the white target.
assert.equal(fc.update(root,Math.PI,1066,[-2,0,.8],true,white),false);
assert.equal(fc.stage,'approach');
assert.notDeepEqual(fc.walkingOverride.target,white);
assert.deepEqual(fc.manualTarget,white);

// Without an explicit pointing lock, the passed white target is still used
// whenever the controller enters the ordinary TURN phase.
const fc2=new FurnitureController(scene);
fc2.id=id;fc2.stage='turn';
const white2=[-1.05,.2];
assert.equal(fc2.update([-1.0,0,.8],0,2000,null,true,white2),false);
assert.equal(fc2.stage,'turn');
assert.deepEqual(fc2.walkingOverride.target,white2);
console.log('PASS: TURN raw position points to white basic target in world/heading-local; facing remains furniture-away; APPROACH stays backward.');
