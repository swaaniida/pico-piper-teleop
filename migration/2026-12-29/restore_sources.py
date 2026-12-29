#!/usr/bin/env python3
"""Restore archived text sources without overwriting existing files or moving hardware."""
import argparse
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--destination',type=Path,required=True)
a=p.parse_args(); dest=a.destination.expanduser().resolve()
source=Path(__file__).resolve().parent/'workspaces'
files=[x for x in source.rglob('*') if x.is_file()]
conflicts=[str(dest/x.relative_to(source)) for x in files if (dest/x.relative_to(source)).exists()]
if conflicts: raise SystemExit('Refusing to overwrite existing files: '+', '.join(conflicts[:10]))
for x in files:
 target=dest/x.relative_to(source); target.parent.mkdir(parents=True,exist_ok=True)
 target.write_text(x.read_text().replace('__RESTORE_HOME__',str(dest)))
 if target.suffix=='.sh': target.chmod(0o755)
print(f'Restored {len(files)} source files to {dest}. Restore binary model assets separately.')
