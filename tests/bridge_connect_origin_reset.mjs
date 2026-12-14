import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {fileURLToPath} from 'node:url';
import {resolve,dirname} from 'node:path';
import {BridgeClient} from '../src/web_runtime.js';

const root=resolve(dirname(fileURLToPath(import.meta.url)),'..');
const source=readFileSync(resolve(root,'src/main.js'),'utf8');
const match=source.match(/function resetAgentOnBridgeConnect\(\)\s*\{([\s\S]*?)\n\}/);
assert(match,'Bridge reset must be an explicit function');
assert.match(source,/bridge\.onConnected\s*=\s*resetAgentOnBridgeConnect\s*;/,
  'use one WebSocket open callback (not an ENV1/frame trigger)');
assert.doesNotMatch(source,/bridge\.onPoses=poses=>\{[^}]*resetHumanoid\(/,
  'ENV1 should never trigger an extra reset');
assert.match(source,/function resetHumanoid\(\)[\s\S]*?mujoco\.mj_resetData\(model,data\)/,
  'reuse the existing full physics reset rather than teleporting only the root');

const calls=[];
const robot={rootPos:[8,-5,.2],jointsMoving:true};
const demo={active:true,stop(){calls.push('stop-demo');if(!this.active)return false;this.active=false;return true;}};
const liveTarget={x:99,y:99};
const env={
  offlineDemo:demo,
  resetHumanoid:()=>{calls.push('reset-robot');robot.rootPos=[0,0,.8];robot.jointsMoving=false;},
  resetTrackingAtDemoBoundary:(started,root)=>{
    calls.push('reset-tracking');assert.equal(started,false);
    assert.deepEqual(root,[0,0,.8],'tracking target must be based on reset root');
    liveTarget.x=root[0]+.5;liveTarget.y=root[1];
  },
  getState:()=>({rootPos:robot.rootPos.slice()}),
  console:{log:(msg)=>calls.push('log')}
};
const callback=Function(...Object.keys(env),`return function resetAgentOnBridgeConnect(){${match[1]}\n};`)(...Object.values(env));

class FakeWebSocket{
  static OPEN=1;
  constructor(url){this.url=url;this.readyState=0;FakeWebSocket.instances.push(this);}
  open(){this.readyState=1;this.onopen?.();}
}
FakeWebSocket.instances=[];
globalThis.WebSocket=FakeWebSocket;
const bridge=new BridgeClient('ws://127.0.0.1:8765');
bridge.onConnected=callback;
bridge.connect();
assert.deepEqual(calls,[],'should not reset while socket is only connecting');
FakeWebSocket.instances[0].open();
assert.deepEqual(calls.slice(0,3),['stop-demo','reset-robot','reset-tracking']);
assert.deepEqual(robot.rootPos,[0,0,.8]);
assert.equal(robot.jointsMoving,false);
assert.deepEqual(liveTarget,{x:.5,y:0});
assert.equal(bridge.state,'connected');
const afterOpen=calls.length;
bridge.handle(new ArrayBuffer(0));
assert.equal(calls.length,afterOpen,'no reset on packets during connection');
bridge.connect();
assert.equal(FakeWebSocket.instances.length,1,'an established connection must not be reset again');
assert.equal(calls.length,afterOpen);
// Reconnect: WebSocket open happens again, so reset exactly once again.
FakeWebSocket.instances[0].readyState=3;
bridge.connect();
assert.equal(FakeWebSocket.instances.length,2);
robot.rootPos=[-3,4,.4];demo.active=false;
FakeWebSocket.instances[1].open();
assert.deepEqual(robot.rootPos,[0,0,.8]);
assert.deepEqual(calls.slice(afterOpen,afterOpen+3),['stop-demo','reset-robot','reset-tracking']);
assert.equal(calls.length,afterOpen+4);
console.log('PASS: Bridge opens reset the agent once to origin; reconnect resets again; packets do not reset');
