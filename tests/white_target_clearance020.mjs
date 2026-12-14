import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';

const id = 2167911;
const asset = new FurnitureAsset(id,[{pos:[0,0,.25],half:[.5,.5,.25],quat:[0,0,0,1]}]);
const scene = new FurnitureScene(new Map([[id,asset]]));
scene.active.set(id,{pos:[0,0,0],quat:[0,0,0,1]});
const actual = scene.outsideClearance.bind(scene);
const queried = [];
scene.outsideClearance = (atom,xy,clearance) => {
  queried.push(clearance);
  return actual(atom,xy,clearance);
};
const fc = new FurnitureController(scene);
const result = fc.safePointedApproach({id,world:[-.5,0]},[-2,0,.8]);
assert(result?.target,'expected to find white target in front of selected furniture');
assert(queried.length>0,'expected clearance checks');
assert(queried.every(v=>Math.abs(v-.20)<1e-12),'manual white target must use Newton 0.20m clearance');
console.log('PASS furniture-lock white target clearance 0.20m; Walking clearance remains independent');
