from pathlib import Path
import sys,os,importlib.util
def fclroot():
 module=importlib.util.find_spec('fcl')
 if module and module.origin:return Path(module.origin).resolve().parent.parent
 # This project computer carries python-fcl in the original private input bundle.
 addon=Path('/opt/ragnar-workbench/ragnar_restored_p20/lib')
 if (addon/'fcl/__init__.py').is_file():return addon
 raise SystemExit('Install the pinned python-fcl dependency from requirements.txt in the current Python environment.')
