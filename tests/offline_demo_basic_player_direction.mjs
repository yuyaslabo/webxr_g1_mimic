import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {demoBasicTargetDirection} from '../src/offline_demo.js';
import {headingLocal} from '../src/web_runtime.js';

// World direction points toward WHITE/basic target, independent of the green
// safe target, manual GUI angle/distance, and furniture position.
const same=(a,b)=>assert(a.every((v,i)=>Math.abs(v-b[i])<1e-9), `${a} != ${b}`);
same(demoBasicTargetDirection([1,2,.75],[4,6]),[.6,.8]);
same(demoBasicTargetDirection([1,2,.75],[-2,2]),[-1,0]);
same(demoBasicTargetDirection([1,2,.75],[1,-1]),[0,-1]);
same(demoBasicTargetDirection([1,2,.75],[1,2],[0,-1]),[0,-1]);
same(demoBasicTargetDirection([1,2,.75],[1,2],[0,0]),[1,0]);
const d=demoBasicTargetDirection([0,0],[0,2]);
const yaw90=[0,0,Math.SQRT1_2,Math.SQRT1_2];
same(headingLocal(yaw90,[d[0],d[1],0]).slice(0,2),[1,0]);
// Ensure mode-specific override continues to win before the demo-only branch.
const main=readFileSync(new URL('../src/main.js',import.meta.url),'utf8');
const start=main.indexOf("if(mode==='walking')");
const override=main.indexOf('if(override?.localTarget && override?.localFacing)',start);
const demo=main.indexOf('if(offlineDemo?.active)playerVec=demoBasicTargetDirection',start);
const vr=main.indexOf('else if(vrState.forwardPoint)playerVec=',start);
assert(start>=0 && override>start && demo>override && vr>demo, 'demo facing is only normal Walking, not Furniture override');
assert.match(main,/demoBasicTargetDirection\(cur\.rootPos,\[targetXY\.x,targetXY\.y\]/);
assert.doesNotMatch(main,/onTarget:\(xy,facing\)=>\s*\{\s*targetXY\.x=xy\[0\];targetXY\.y=xy\[1\];\s*playerDirection\.angleDeg/);
assert.match(main,/else \{const a=playerDirection\.angleDeg\*Math\.PI\/180;playerVec=/);
console.log('PASS: offline Walking direction uses WHITE/basic target, correct heading frame, normal online UI, approach override preserved');
