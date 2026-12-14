import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {PolicyRouter} from '../src/web_runtime.js';
import {SafeTargetPlanner} from '../src/target_navigation.js';
import {FurnitureController} from '../src/furniture_controller.js';

const main=readFileSync(new URL('../src/main.js',import.meta.url),'utf-8');
assert.match(main,/contactConfig=\{enabled:true,/);
assert.match(main,/addFolder\('VaM Contact \(VFC1\)'\)/);
assert.match(main,/\.name\('Apply VFC1'\)/);
assert.doesNotMatch(main,/addFolder\('VaM contact feedback \(VFC1 -/);
assert.match(main,/addFolder\('VR Grab'\)/);
assert.match(main,/addFolder\('Action Noise \(OU\)'\)/);
assert.match(main,/add\(policyRouter,'noiseEnabled'\)/);
assert.match(main,/add\(policyRouter,'noiseStd',0,\.10,\.0005\)/);
assert.match(main,/add\(policyRouter,'noiseMs',0,1000,10\)/);
assert.match(main,/policyRouter\.noiseFrequency=SIM_HZ\/Number\(value\)/);

const p=new PolicyRouter();
assert.equal(p.noiseEnabled,true);
assert.equal(p.noiseStd,.0025);
assert.equal(p.noiseMs,180);
const zero=new Float32Array(29);
const originalRandom=Math.random;
try{
  Math.random=()=>.5;
  p.aStd=new Array(29).fill(2);
  p.noiseStd=.025;
  const a=p.applyOu(zero);
  const rho=Math.exp(-(1/30)/.180);
  const rand=Math.sqrt(-2*Math.log(.5))*Math.cos(Math.PI);
  const expected=.025*Math.sqrt(1-rho*rho)*rand*2;
  assert(Math.abs(a[0]-expected)<1e-8, 'OU noise std and action unnormalize multiplier');
  p.noiseEnabled=false;
  p.resetNoise();
  assert.equal(p.state[0],0);
  assert.deepEqual(Array.from(p.applyOu(zero)),Array(29).fill(0));
  p.noiseEnabled=true;
  p.noiseStd=0;
  assert.deepEqual(Array.from(p.applyOu(zero)),Array(29).fill(0));
  p.noiseStd=.025;
  p.noiseFrequency=60;
  const b=p.applyOu(zero);
  assert(Math.abs(b[0])<Math.abs(a[0]), 'control period reflected in first OU sample');
}finally{Math.random=originalRandom;}
const scene={active:new Map(),assets:new Map()};
assert.equal(new SafeTargetPlanner(scene).nearEscapeStep,.4);
assert.equal(new FurnitureController(scene).exitExtraDistance,1.0);
console.log('PASS VFC1 enabled; shortened UI labels; OU GUI/normalization/disable/rate; 1.0 exit and .40 near escape');
