import {build} from 'esbuild';
import {readFileSync as read, writeFileSync as write} from 'node:fs';
import {gzipSync} from 'node:zlib';
import {join,dirname} from 'node:path';
import {createRequire} from 'node:module';

const out=process.argv[2];
const root=dirname(createRequire(import.meta.url).resolve('three'));
const license=read(join(root,'..','LICENSE'),'utf8');
const result=await build({entryPoints:['review.js'],bundle:true,write:false,minify:true});
const payload=gzipSync(read(join(out,'ASPIRE-F450.glb'))).toString('base64');
write(join(out,'F450.html'),read('viewer.html','utf8')
  .replace('MODEL_DATA',()=>payload)
  .replace('VIEWER_CODE',()=>'/* '+license+' */\n'+result.outputFiles[0].text.replaceAll('</script','<\\/script')));
