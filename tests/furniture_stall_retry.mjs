import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const aid=2167911,bid=6060174;
const asset=id=>new FurnitureAsset(id,[{pos:[0,0,.25],half:[.5,.5,.25],quat:[0,0,0,1]}]);
const scene=new FurnitureScene(new Map([[aid,asset(aid)],[bid,asset(bid)]]));
scene.active.set(aid,{pos:[0,0,0],quat:[0,0,0,1]});
scene.active.set(bid,{pos:[5,0,0],quat:[0,0,0,1]});

function activeController(){
 const fc=new FurnitureController(scene);
 fc.id=aid;fc.locked=null;fc.stage='active';
 fc.pair=[[0,0,.75],[0,0,1.2]];
 return fc;
}
// 1: A stalled, low root just outside the target furniture must use the
// Furniture policy to exit and preserve a retry for the same atom ID.
const c=activeController();
assert(c.update([.9,0,.30],0,1000));
assert.equal(c.stage,'active');
assert(c.update([.9,0,.30],0,1500));
assert.equal(c.stage,'active');
assert(c.update([.9,0,.30],0,2001));
assert.equal(c.stage,'exit');
assert.equal(c._stallRetryKey,aid);
assert.equal(c.locked,aid);
assert(c.exitPair);
const exit=c.exitPair[0].slice();
assert(Math.hypot(exit[0]-.9,exit[1])>.5,'normal exit goal may be distant');
assert.equal(c.stallRetryEscapeStep,.20,'short retreat after stalled approach');
assert.equal(c.update([.9,0,.30],0,2050),true,'already outside clearance must not immediately complete retry');
assert.equal(c.stage,'exit');
assert.equal(c.update([1.09,0,.30],0,2080),true,'19cm progress is not enough');
assert.equal(c.stage,'exit');
assert.equal(c.update([1.10,0,.35],0,2100),false,'20cm outward travel and clearance should finish before reaching far exit goal');
assert.equal(c.stage,'pending');
assert(Math.hypot(exit[0]-1.10,exit[1])>.25,'must not chase a distant waypoint to finish');
assert.equal(c.id,null);
assert.equal(c.locked,aid,'retry preserves the original furniture');
assert.equal(c._stallRetryKey,aid);
assert(!c.cooldown.has(aid),'automatic retry must skip manual cooldown');
assert.equal(c.update([exit[0],exit[1],.35],Math.PI,2150,null,true),false);
assert(['turn','approach'].includes(c.stage),'retry must start approach even beyond the ordinary near gate');
assert.equal(c.id,aid);
assert.equal(c._stallRetryKey,null,'retry flag cleared when approach starts');

// 2: Horizontal movement should not be mistaken for a stalled climb.
const moving=activeController();
for(let n=0;n<=15;n++)moving.update([.9+.04*n,.05,.30],0,1000+n*150);
assert.equal(moving.stage,'active');

// 3: No retry from the occupied footprint. Outside + stalled should
// trigger regardless of the difference between root and root-target height.
const inside=activeController();
for(let n=0;n<6;n++)inside.update([0,0,.3],0,1000+n*350);
assert.equal(inside.stage,'active');
for(const targetHeight of [.37, .30, .20]){
 const gap=activeController();gap.pair=[[0,0,targetHeight],[0,0,1.2]];
 assert.equal(gap.update([.9,0,.30],0,1000),true);
 assert.equal(gap.update([.9,0,.30],0,2001),true);
 assert.equal(gap.stage,'exit',`target root Z=${targetHeight} should not gate stalled retry`);
 assert.equal(gap._stallRetryKey,aid);
}
// Changing the target Z during an apparent stall still restarts the timer:
// only the target-relative HEIGHT GAP gate has been removed.
const changingGoal=activeController();
changingGoal.update([.9,0,.30],0,1000);
changingGoal.pair=[[0,0,.40],[0,0,1.2]];
changingGoal.update([.9,0,.30],0,1800);
assert.equal(changingGoal.stage,'active');
changingGoal.update([.9,0,.30],0,2700);
assert.equal(changingGoal.stage,'active');
changingGoal.update([.9,0,.30],0,2801);
assert.equal(changingGoal.stage,'exit');
// Vertical root motion is still progress and should reset stall detection.
const vertical=activeController();
vertical.update([.9,0,.30],0,1000);
vertical.update([.9,0,.34],0,1600);
vertical.update([.9,0,.34],0,2100);
assert.equal(vertical.stage,'active');
vertical.update([.9,0,.34],0,2601);
assert.equal(vertical.stage,'exit');

// 4: A user-requested exit still completes solely on clearance and does not
// create an automatic retry lock.
const manual=activeController();
assert(manual.requestExit([.9,0,.3],0));
assert.equal(manual.update([.9,0,.3],0,1200),false);
assert.equal(manual.stage,'idle');
assert.equal(manual.locked,null);

// 5: A manual selection of other furniture during a stall exit wins over
// the automatic retry; it must not return to the old furniture.
const select=activeController();
select.update([.9,0,.3],0,1000);
select.update([.9,0,.3],0,2010);
assert.equal(select.stage,'exit');
assert.equal(select.enter(bid),true);
select.manualTarget=[4,0];select.manualFacing=[1,0];
assert.equal(select._stallRetryKey,null);
assert.equal(select._stallExit,false);
assert.equal(select.update([.9,0,.3],0,2060),false);
assert.equal(select.stage,'pending');
assert.equal(select.locked,bid);

// 6: If no geometrically valid exit target can be found, keep Furniture active.
const impossible=activeController();
impossible.findExit=()=>null;
impossible.update([.9,0,.3],0,1000);
impossible.update([.9,0,.3],0,2010);
assert.equal(impossible.stage,'active');
assert.equal(impossible._stallRetryKey,null);


// 7: Retry exit fallback must NOT repeatedly push the target 1.0m away.
// Ordinary manual exit still uses the unchanged 1.0m extension (tested
// separately in exit_extension_rescue_stability.mjs).
const noExtend=activeController();
noExtend.update([.9,0,.30],0,1000);
noExtend.update([.9,0,.30],0,2050);
assert.equal(noExtend.stage,'exit');
const originalGoal=noExtend.exitPair[0].slice();
const findExitOriginal=noExtend.findExit.bind(noExtend);
let replanCalls=0;
noExtend.findExit=(...args)=>{replanCalls++;return findExitOriginal(...args);};
noExtend.update([.9,0,.30],0,3100);
assert.equal(noExtend.stage,'exit');
assert.deepEqual(noExtend.exitPair[0],originalGoal,'retry exit must hold the original nearby goal');
assert.equal(replanCalls,0,'stall retry must not trigger 1.0m exit-extension search');

// 8: Displacement across the robot but NOT along the retreat direction
// cannot prematurely finish a retry. Safety also requires all furniture
// clearances, independently of projected travel distance.
const transverse=activeController();
transverse.update([.9,0,.30],0,1000);
transverse.update([.9,0,.30],0,2050);
assert.equal(transverse.stage,'exit');
assert.equal(transverse.update([.9,.35,.30],0,2200),true,'sideways motion must not count as outward retreat');
assert.equal(transverse.stage,'exit');
console.log('PASS furniture stall retry: height gap not required, root XY/Z progress + goal-change guards retained, 0.20m short exit, no extension, preserves reapproach and transfer');
