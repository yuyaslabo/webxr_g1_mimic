import assert from 'node:assert/strict';
import {FurnitureController} from '../src/furniture_controller.js';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {OfflineFurnitureDemo} from '../src/offline_demo.js';

const id=2167911;
// Unobstructed synthetic target surface: check the exact chosen angle rather
// than merely testing that the configured range is stored.
const root=[0,0,.8];
const f={asset:{roots:[[0,0,0]],lookup:()=>[-10,false]},q:[0,0,0,1]};
const scene={get:k=>k===id?f:null,localXY:()=>[0,0]};
const fc=new FurnitureController(scene);
const elevation=pair=>{
 assert(pair,'selected a target');
 const d=pair[1].map((v,i)=>v-pair[0][i]);
 return Math.atan2(d[2],Math.hypot(d[0],d[1]))*180/Math.PI;
};
assert(Math.abs(elevation(fc.selectPair(id,root,0))-85)<1e-5,'online default 85-degree first candidate');
fc.demoHeadAngleRange=[0,90];
for(const [random,expected] of [[()=>0,0],[()=>.5,45],[()=>.75,67.5],[()=>1,90]]){
 fc.demoRandom=random;
 assert(Math.abs(elevation(fc.selectPair(id,root,0))-expected)<1e-5,
  `offline head initial target should use ${expected} degrees`);
}
assert(Math.abs(elevation(fc.selectPair(id,root,0,true))-85)<1e-5,
  'explicit max-elevation refresh must keep original maximum');
fc.demoHeadAngleRange=null;
assert(Math.abs(elevation(fc.selectPair(id,root,0))-85)<1e-5,
 'non-demo head target selection must remain unchanged');

// Verify toggling by actual demo start/stop rather than a manual controller flag.
const asset=new FurnitureAsset(id,[{pos:[0,0,.28],half:[.6,.4,.28],quat:[0,0,0,1]}]);
const realScene=new FurnitureScene(new Map([[id,asset]]));
const realController=new FurnitureController(realScene);
const demo=new OfflineFurnitureDemo({scene:realScene,controller:realController,random:()=>.5});
assert.equal(demo.update(root,1000,false),'started');
assert.deepEqual(realController.demoHeadAngleRange,[0,90]);
assert.equal(realController.demoRandom,demo.random);
assert.equal(demo.update(root,2000,true),'stopped');
assert.equal(realController.demoHeadAngleRange,null);
assert.equal(demo.update(root,3000,false),'started');
assert.deepEqual(realController.demoHeadAngleRange,[0,90]);
demo.enabled=false;
demo.update(root,4000,false);
assert.equal(realController.demoHeadAngleRange,null);
console.log('PASS: offline-only uniform 0..90 head elevation; refresh and connected operation unchanged');
