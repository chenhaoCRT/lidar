"""Build console/index.html from frontend/index.html, as `node frontend/build.mjs` does, for machines
without node (the Orange Pi). The two must produce the same bytes: the single POINT_CLOUD marker is
replaced by the contents of pointcloud.js, written to a temporary name and renamed into place.

    python frontend/build.py [output-file]      default: console/index.html
"""
import re,sys
from pathlib import Path
root=Path(__file__).resolve().parent.parent
template=(root/'frontend/index.html').read_bytes()
cloud=(root/'frontend/pointcloud.js').read_bytes()
marker=b'/* POINT_CLOUD */'
if template.count(marker)!=1: sys.exit('frontend/index.html must contain the marker exactly once')
page=re.sub(re.escape(marker),lambda found:cloud,template)
target=Path(sys.argv[1]) if len(sys.argv)>1 else root/'console/index.html'
temporary=target.with_name(target.name+'.tmp')
temporary.write_bytes(page)
temporary.replace(target)
print('built',target,len(page),'bytes')
