import assert from 'node:assert/strict';
import {FurnitureAsset,FurnitureScene} from '../src/furniture_assets.js';
import {FurnitureController} from '../src/furniture_controller.js';
import {OfflineFurnitureDemo} from '../src/offline_demo.js';

const distance=(a,b)=>Math.max(Math.abs(a[0]-b[0]),Math.abs(a[1]-b[1]));
let diagonalChoices=0;
const run=(count,seed)=>{
 const ids=Array.from({length:count},(_,i)=>10000+i);
 const assets=new Map(ids.map(id=>[id,new FurnitureAsset(id,[{pos:[0,0,.28],half:[.62,.42,.28],quat:[0,0,0,1]}])]));
 const scene=new FurnitureScene(assets),controller=new FurnitureController(scene);
 const rng=()=>{seed=(seed*1664525+1013904223)>>>0;return seed/4294967296;};
 const demo=new OfflineFurnitureDemo({scene,controller,random:rng});
 const root=[0,0,.8];
 let now=1000;
 assert.equal(demo.update(root,now,false),'started');
 assert.equal(demo.placed,count);
 assert.equal(demo.gridCells.size,count);
 assert.equal(distance(demo.gridCells.get(demo.selected),[0,0]),1,'start on nearest ring');
 const cells=[...demo.gridCells.values()];
 for(let i=0;i<cells.length;i++)for(let j=i+1;j<cells.length;j++)
   assert.notDeepEqual(cells[i],cells[j],'each furniture has a distinct grid cell');
 if(count>1){
  // There must be at least one 8-neighbor for every placed furniture so normal
  // demo selection never has to leave the current 3m neighborhood.
  for(const cell of cells)assert(cells.some(other=>distance(cell,other)===1),
    `an isolated furniture at ${cell} would cause a long-distance selection`);
 }
 for(let step=0;step<30&&count>1;step++){
  const from=demo.selected,priorCell=demo.gridCells.get(from);
  controller.stage='active';controller.id=from;
  demo.update(root,now+=1000,false);
  assert.equal(demo.policyStartedAt,now);
  demo.update(root,now+=demo.holdSeconds*1000,false);
  const chosen=demo.gridCells.get(demo.selected);
  assert.equal(distance(priorCell,chosen),1,
    `transition ${step} should choose one of 8 adjacent cells, ${priorCell} -> ${chosen}`);
  if(Math.abs(priorCell[0]-chosen[0])===1 && Math.abs(priorCell[1]-chosen[1])===1)diagonalChoices++;
  assert.notEqual(from,demo.selected);
  assert.equal(controller.stage,'exit','furniture transfer must still exit previous furniture');
 }
 // Bridge reconnect removes demo layout and its indexing.
 demo.update(root,now+1000,true);
 assert.equal(demo.gridCells.size,0);
};
for(const count of [2,3,4,6,9])for(const seed of [1,17,91])run(count,seed);
assert(diagonalChoices>0,'diagonal grid selection must be reachable and tested');
console.log('PASS: demo 3m grid stays connected; 8-neighbor random picks incl diagonals, policy timer and bridge reconnect');
