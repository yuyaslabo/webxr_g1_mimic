import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const id=2167911;
const scene=new FurnitureScene(new Map([[id,new FurnitureAsset(id,[
 {pos:[0,0,.225],half:[.6,.45,.225],quat:[0,0,0,1]}
])]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const ctrl=new FurnitureController(scene);
ctrl.id=id;ctrl.stage='exit';
ctrl.exitPair=[[1.2,0,.75],[1.2,0,1.2]];
ctrl.findExit=(_root,_heading,minDist)=>[[minDist,0,.75],[minDist,0,1.2]];
const root=[0,0,.7];
const close=(x,y)=>assert(Math.abs(x-y)<1e-6,`${x} != ${y}`);
const expected=(base,delta,t)=>base+delta*(t*t*(3-2*t));
const check=(x)=>{
 close(ctrl.worldPair()[0][0],x);
 close(ctrl.worldPair()[1][0],x);
 close(ctrl.worldPair()[0][2],.75);
 close(ctrl.worldPair()[1][2],1.2);
};
ctrl.update(root,0,1000);
ctrl.update(root,0,2000); // 1-second stall plans the 1-m extension
assert(ctrl._exitTargetMotion,'ordinary exit must schedule a transition');
check(1.2); // no instantaneous target jump on stall tick
for(const [time,t] of [[2200,.25],[2400,.5],[2600,.75],[2800,1]]){
 ctrl.update(root,0,time);
 check(expected(1.2,1,t));
}
assert.equal(ctrl._exitTargetMotion,null);
ctrl.update(root,0,3000); // second stall: another 1m extension
assert(ctrl._exitTargetMotion);
check(2.2);
ctrl.update(root,0,3400);
check(2.7);
// Cancelling the exit discards any pending interpolation state.
ctrl.reset();
assert.equal(ctrl._exitTargetMotion,null);
assert.equal(ctrl.worldPair(),null);
console.log('PASS smoothstep exit-stall Root/Head targets, successive +1m increments, reset');
