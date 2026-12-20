#!/usr/bin/env python3
"""Stage a release as a new directory. No source or run files are overwritten."""
import csv, hashlib, io, os, sys, zipfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
dest=Path(sys.argv[1]).resolve()
if dest==root or root in dest.parents:raise SystemExit('output must be outside source')
name='PROJECT_CODE_A_R02_CFG03_CUSTOMER_VSIM_001'
manifest='reports/SHA256_MANIFEST_CFG03.csv'
allowed=set('config include src tests python postprocessor simulator inputs evidence research docs reports logs tools README.md WORKFLOW.md CMakeLists.txt QUICK_START_CN.md run_project_a.sh RECOVERY_CHECKPOINT.json .gitignore'.split())
buf=io.StringIO();w=csv.writer(buf);w.writerow(['path','bytes','sha256','mode'])
stamp=(2020,1,1,0,0,0)
def write(z,key,data,mode):
    info=zipfile.ZipInfo(name+'/'+key,stamp)
    info.create_system=3
    info.external_attr=(0o100000|mode)<<16
    z.writestr(info,data,compress_type=zipfile.ZIP_DEFLATED,compresslevel=6)
with zipfile.ZipFile(dest,'x') as z:
    for folder in sorted(allowed):
        node=root/folder
        if not node.exists():raise SystemExit('required '+folder)
        for p in sorted(node.rglob('*')) if node.is_dir() else [node]:
            key=p.relative_to(root).as_posix()
            if p.is_symlink():raise SystemExit('link '+key)
            if not p.is_file() or key==manifest or any(x in ('.git','.idea','__pycache__','.DS_Store','.cache','CMakeFiles') or x.startswith('cmake-build-') for x in p.parts) or p.suffix in ('.pyc','.o','.a'):continue
            data=p.read_bytes()
            mode=0o755 if p.suffix=='.sh' or p.stat().st_mode&0o111 else 0o644
            w.writerow([key,len(data),hashlib.sha256(data).hexdigest(),oct(mode)])
            write(z,key,data,mode)
    write(z,manifest,buf.getvalue().encode(),0o644)
print(dest,hashlib.sha256(dest.read_bytes()).hexdigest())
