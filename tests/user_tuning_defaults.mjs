import assert from 'node:assert/strict';
import fs from 'node:fs';
import {SafeTargetPlanner} from '../src/target_navigation.js';

const main=fs.readFileSync(new URL('../src/main.js',import.meta.url),'utf8');
assert.match(main,/const ARM_KD_SCALE = 1\.5;/);
assert.match(main,/gui\.close\(\)/,'main panel starts collapsed');
assert.match(main,/const cameraFollow=\{enabled:true,smoothTime:\.20,heightOffset:\.05\};/);
assert.match(main,/const safeNavInfo=\{mode:'DIRECT',obstacles:0,clearance:\.20,/);
assert.match(main,/MeshStandardMaterial\(\{color:0x8bad68,roughness:\.82,transparent:true,opacity:1\.0\}\)/);
const nav = new SafeTargetPlanner({active:new Map(),assets:new Map()});
assert.equal(nav.clearance,0.20);
assert.equal(nav.nearEscapeStep,0.40);
console.log('PASS: custom defaults: arm Kd 1.5, furniture opacity 1.0, clearance .20, near escape .40, camera follow ON');
