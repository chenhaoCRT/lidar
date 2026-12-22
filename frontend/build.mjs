import {readFileSync,writeFileSync,renameSync} from 'node:fs';
const file=p=>new URL(p,import.meta.url);
const read=p=>readFileSync(file(p),'utf8');
const html=read('index.html').replace('/* POINT_CLOUD */',()=>read('pointcloud.js'));
new Function(html.split('<script>')[1].split('</script>')[0]);
writeFileSync(file('../console/index.html.tmp'),html);
renameSync(file('../console/index.html.tmp'),file('../console/index.html'));
