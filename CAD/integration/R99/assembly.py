"""RAGNAR V2. One assembly entry point. Start with python3 -B assembly.py.
The selected base is a native Build123d/Astra solid bank. To rebuild it, run rebuild.py --inputs ... in a fresh extraction.
"""
from pathlib import Path
from runtime99 import fclroot
import argparse,sys,os,subprocess
HERE=Path(__file__).resolve().parent
def run():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--base',type=Path,help='path containing the verified stand/ and cache/ of the Astra replay')
 p.add_argument('--task',choices=['current','yaw','rigid','limits','reference'],default='current')
 opt=p.parse_args()
 local=HERE/'core'
 site=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13')
 selected=opt.base.resolve()if opt.base else (local if (local/'stand/P.json').is_file() else site)
 if not (selected/'stand/P.json').is_file():raise SystemExit('Supply --base or run python3 -B rebuild.py --inputs /folder/containing/the/inputs')
 if not (selected/'stand/G05.json').is_file():raise SystemExit('Complete the G05 guard stage via rebuild.py --stage guard')
 dest={'current':'assembly98.py','yaw':'cross99.py','rigid':'rigid99.py','limits':'limits99.py','reference':'localorigin.py'}[opt.task]
 env=dict(os.environ,PYTHONPATH=os.pathsep.join([str(HERE),str(selected),str(fclroot())]),PYTHONDONTWRITEBYTECODE='1',OCP_NUM_THREADS='2',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',RAGNAR_CACHE=str(selected/'cache'))
 print('Building',dest,'using',selected,flush=True)
 subprocess.run([sys.executable,'-Bu',str(HERE/dest)],cwd=selected,env=env,check=True)
if __name__=='__main__':run()
