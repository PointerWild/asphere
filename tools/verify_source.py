#!/usr/bin/env python3
"""Check an untouched source tree immediately after extraction."""
import csv,hashlib
from pathlib import Path
root=Path(__file__).resolve().parents[1]
manifest=root/'reports/SHA256_MANIFEST_CFG03.csv'
files={str(p.relative_to(root)) for p in root.rglob('*') if p.is_file() and p!=manifest}
rows=list(csv.DictReader(manifest.open(encoding='utf-8')))
want={row['path'] for row in rows}
if len(rows)!=len(want) or files!=want:
    raise SystemExit('unexpected/deleted path or duplicate row '+repr(files^want))
for row in rows:
    p=root/row['path']
    if p.is_symlink() or p.stat().st_size!=int(row['bytes']) or hashlib.sha256(p.read_bytes()).hexdigest()!=row['sha256']:
        raise SystemExit('mismatch '+row['path'])
print('PASS complete source manifest',len(rows),'files')
