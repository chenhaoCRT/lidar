"""One-time correction for the Orange Pi image with a trailing ALL rule."""
from pathlib import Path
import os,subprocess,tempfile,stat
p=Path('/etc/sudoers')
d=Path('/etc/sudoers.d')
rule=d/'scan-motion'
expected=b'HwHiAiUser ALL=(root) NOPASSWD: /usr/bin/systemctl start scan-motion.service'
include=b'@includedir /etc/sudoers.d'
user=b'HwHiAiUser ALL=(ALL) ALL'
original=p.read_bytes()
def check(condition):
    if not condition: raise SystemExit('Unexpected policy; no changes')
def validate(path):
    subprocess.run(['/usr/sbin/visudo','-cf',str(path)],check=True)
for f in (p,rule):
    check(not f.is_symlink() and f.stat().st_uid==0 and stat.S_IMODE(f.stat().st_mode)==0o440)
check(rule.read_bytes().strip()==expected)
check({x.name for x in d.iterdir()}=={'README','scan-motion'})
check(not any(x.strip() and not x.lstrip().startswith('#') for x in (d/'README').read_text().splitlines()))
check(original.rstrip().endswith(include+b'\n'+user))
validate(p)
candidate=original.rstrip()[:-(len(include)+1+len(user))]+user+b'\n'+include+b'\n'
with tempfile.TemporaryDirectory(dir='/etc',prefix='scan-policy-') as tmp:
    q=Path(tmp)/'sudoers'
    q.write_bytes(candidate)
    q.chmod(0o440)
    validate(q)
    check(p.read_bytes()==original and rule.read_bytes().strip()==expected)
    backup=Path('/etc/sudoers.before-scan-order')
    os.link(p,backup)
    os.replace(q,p)
    try:
        validate(p)
    except BaseException:
        os.replace(backup,p)
        raise
    print('Saved previous policy at',backup)
