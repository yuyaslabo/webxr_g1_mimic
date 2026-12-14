import assert from 'node:assert/strict';
import fs from 'node:fs';
import {readContactSupport} from '../src/contact_support.js';
import {BridgeClient} from '../src/web_runtime.js';

const nbody=35, model={nbody};
const ext=new Float64Array(6*nbody),applied=new Float64Array(6*nbody);
const bodyIds=Array.from({length:31},(_,i)=>i+1);
ext[6*4+5]=32;
ext[6*7+5]=18;
applied[6*7+2]=18; // external VR grab force, not contact
ext[6*2+5]=-12;
let ncall=0;
const support=readContactSupport({mj_rnePostConstraint:()=>{ncall++;}},model,{cfrc_ext:ext,xfrc_applied:applied},bodyIds);
assert.equal(ncall,1);
assert.equal(support[3],32);
assert.equal(support[6],0);
assert.equal(support[1],0);
assert.equal(support.reduce((a,b)=>a+b,0),32);
assert.throws(()=>readContactSupport({},model,{cfrc_ext:ext,xfrc_applied:applied},bodyIds),/mj_rnePostConstraint/);

// Verify the actual browser serializer, not a synthetic packet.
globalThis.WebSocket={OPEN:1};
const client=new BridgeClient();
let raw=null;
client.ws={readyState:1,send:bytes=>{raw=bytes;}};
const state={xpos:new Float64Array(3*nbody),xquat:new Float64Array(4*nbody),qpos:new Float64Array(36)};
for(let b=0;b<nbody;b++)state.xquat[4*b]=1;
for(let i=0;i<31;i++)state.xpos[3*(i+1)+2]=.7;
const joints=Array.from({length:29},(_,i)=>({qpos:7+i}));
client.sendMVR2(model,state,bodyIds,joints,support);
assert.ok(raw instanceof ArrayBuffer);
assert.equal(raw.byteLength,1116);
const dv=new DataView(raw);
assert.equal(Buffer.from(raw,0,4).toString(),'MVR2');
assert.equal(dv.getUint32(4,true),1108);
assert.equal(dv.getFloat32(8+(246+3)*4,true),32);
// This fixture is parsed by Python Bridge tests as a real cross-language packet.
fs.writeFileSync(new URL('./_mvr2_fixture.bin',import.meta.url),Buffer.from(raw));
console.log('PASS contact support and MVR2 browser serializer');
