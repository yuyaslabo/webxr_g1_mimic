import assert from 'node:assert/strict';
import fs from 'node:fs';
import {PolicyRouter} from '../src/web_runtime.js';
import {StallNoiseFallback, RecoveryStallNoise} from '../src/recovery_stall_noise.js';

const q0=[0,0,0,1];
const yaw=(degrees)=>[0,0,Math.sin(degrees*Math.PI/360),Math.cos(degrees*Math.PI/360)];
const p0=[0,0,.23];
const near=(actual,expected,msg)=>assert(Math.abs(actual-expected)<1e-7,`${msg}: ${actual} vs ${expected}`);

// Recovery: after two seconds of genuine inactivity ramp from GUI .01 to .08
// across 5 seconds, without cutting off the boost at the old 2.5s limit.
const f=new StallNoiseFallback();
assert.equal(RecoveryStallNoise,StallNoiseFallback,'legacy import stays valid');
assert.equal(f.update('walking',p0,q0,0),null);
assert.equal(f.update('recovery',p0,q0,10),null);
assert.equal(f.update('recovery',p0,q0,2009),null);
assert.equal(f.effectiveStd(.01),undefined);
assert.equal(f.update('recovery',p0,q0,2010),'boost');
assert.equal(f.active,true);
near(f.effectiveStd(.01),.01,'at activation noise remains baseline');
assert.equal(f.update('recovery',[.04,0,.23],yaw(10),3010),null);
near(f.effectiveStd(.01),.024,'1s linear ramp');
assert.equal(f.update('recovery',[.04,0,.23],yaw(10),4510),null);
near(f.effectiveStd(.01),.045,'2.5s linear ramp');
assert.equal(f.update('recovery',[.04,0,.23],yaw(10),7010),null);
near(f.effectiveStd(.01),.08,'5s cap');
assert.equal(f.update('recovery',[.04,0,.23],yaw(10),20010),null);
near(f.effectiveStd(.01),.08,'hold maximum throughout continued stall');
assert.equal(f.update('recovery',[.13,0,.23],q0,20100),'normal','movement cancels ramp');
assert.equal(f.active,false);
assert.equal(f.effectiveStd(.01),undefined);
assert.equal(f.update('recovery',[.13,0,.23],q0,22099),null);
assert.equal(f.update('recovery',[.13,0,.23],q0,22100),'boost','2s cooldown and fresh 2s stall');
assert.equal(f.update('furniture',[.13,0,.23],q0,22101),'normal','non-exit furniture cancels');
assert.equal(f.update('walking',[.13,0,.23],q0,25000),null);

// Relative to the actual GUI setting, not an invisible hardcoded .01.
const dynamic=new StallNoiseFallback();
dynamic.update('recovery',p0,q0,0);
dynamic.update('recovery',p0,q0,2000);
dynamic.update('recovery',p0,q0,4500);
near(dynamic.effectiveStd(.02),.05,'GUI .02 baseline at half ramp');
dynamic.update('recovery',p0,q0,7000);
near(dynamic.effectiveStd(.02),.08,'GUI .02 baseline cannot exceed .08 during ramp');

// Height progress resets detection even without walking; rotate-to-stand
// progress also prevents a false stationary trigger.
const h=new StallNoiseFallback();
h.update('recovery',p0,q0,0);
assert.equal(h.update('recovery',[0,0,.31],q0,1900),null);
assert.equal(h.update('recovery',[0,0,.31],q0,2200),null);
assert.equal(h.update('recovery',[0,0,.31],q0,3900),'boost');
assert.equal(h.update('recovery',[0,0,.31],yaw(35),3950),'normal');
const turn=new StallNoiseFallback();
turn.update('recovery',p0,q0,0);
turn.update('recovery',p0,yaw(24),1600);
assert.equal(turn.update('recovery',p0,yaw(24),2000),null);
assert.equal(turn.update('recovery',p0,yaw(24),3600),'boost');

// Exiting furniture uses a shorter 1s stall detector. Noise never applies
// to active furniture, approach or turning phases.
const exit=new StallNoiseFallback();
assert.equal(exit.update('furniture_exit',p0,q0,0),null);
assert.equal(exit.update('furniture_exit',p0,q0,999),null);
assert.equal(exit.update('furniture_exit',p0,q0,1000),'boost');
exit.update('furniture_exit',p0,q0,3500);
near(exit.effectiveStd(.01),.045,'furniture exit half-ramp');
assert.equal(exit.update('furniture_exit',p0,yaw(31),3600),'normal','rotation stops furniture boost');
assert.equal(exit.update('furniture_exit',p0,yaw(31),5600),'boost','restarts if still stuck');
assert.equal(exit.update('disabled',p0,yaw(31),5650),'normal','noise disabled cancels active boost');
exit.update('recovery',p0,q0,8000);
assert.equal(exit.update('recovery',p0,q0,10000),'boost');
assert.equal(exit.update('furniture_exit',p0,q0,10001),'normal','mode switch clears old OU ramp');
assert.equal(exit.update('furniture_exit',p0,q0,11001),'boost','new mode has own 1s timer');
exit.reset();
assert.equal(exit.update('furniture_exit',p0,q0,15000),null);

// Noise overrides the action output only; the GUI value must remain untouched.
const router=new PolicyRouter({action_noise_std:.01});
assert.equal(router.noiseStd,.01);
router.aStd=new Array(29).fill(2);
const raw=new Float32Array(29);
const original=Math.random;
try {
 Math.random=()=>.5;
 const regular=router.applyOu(raw);
 router.resetNoise();
 const boosted=router.applyOu(raw,.04);
 near(boosted[0],regular[0]*4,'temporary override scaling at equivalent OU state');
 assert.equal(router.noiseStd,.01,'the baseline GUI parameter is unchanged');
 router.resetNoise();
 assert.equal(router.state[0],0);
 near(router.applyOu(raw)[0],regular[0],'baseline restored after OU state reset');
 router.noiseEnabled=false;router.resetNoise();
 assert.deepEqual(Array.from(router.applyOu(raw,.08)),Array(29).fill(0),'global OU disabled also disables ramp');
}finally{Math.random=original;}

const main=fs.readFileSync(new URL('../src/main.js',import.meta.url),'utf8');
assert.match(main,/new PolicyRouter\(\{action_noise_std:\.01\}\)/);
assert.match(main,/new StallNoiseFallback\(/);
assert.match(main,/stallNoiseFallback\.update\(/);
assert.match(main,/mode==='furniture'&&furnitureController\.stage==='exit'\?'furniture_exit'/);
assert.match(main,/stallNoiseFallback\.effectiveStd\(policyRouter\.noiseStd\)/);
assert.match(main,/policyRouter\.resetNoise\(\)/);
console.log('PASS Recovery/Furniture EXIT OU ramp: 2s/1s stall, .01 -> .08 in 5s, progress/reset, global baseline isolated');
