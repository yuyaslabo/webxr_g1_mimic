// Populate a static list of pre-registered Newton MJCF colliders at build/start time.
// No UDP 9002 receiver and no runtime XML generation.
import {mkdir, readdir, writeFile} from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
const root=path.dirname(fileURLToPath(import.meta.url));
const dir = path.join(root,'public/furniture');
await mkdir(dir,{recursive:true});
const files = (await readdir(dir))
  .filter(name => /^atom_\d+\.xml$/.test(name) && Number(name.slice(5,-4)) <= 0xffffff)
  .sort((a,b) => Number(a.slice(5,-4))-Number(b.slice(5,-4)));
const referenceDir=path.join(dir,'reference');
await mkdir(referenceDir,{recursive:true});
const referenceFiles=(await readdir(referenceDir)).filter(name=>files.includes(name)).sort();
await writeFile(path.join(dir,'manifest.json'),JSON.stringify({format:1,files,referenceFiles},null,2)+'\n');
console.log(`[Furniture] ${files.length} pre-registered XML asset(s) indexed (public/furniture)`);
