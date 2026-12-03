"""Install this standalone checkout and apply its documented dependency patches."""
from pathlib import Path
import os
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]

def run(*args,**kwargs):
    subprocess.run([str(value) for value in args],check=True,**kwargs)

if __name__=='__main__':
    run('git','submodule','update','--init','dependencies/GEM-X','dependencies/HoloMotion',cwd=ROOT,env={**os.environ,'GIT_LFS_SKIP_SMUDGE':'1'})
    for name,patch in [('GEM-X','gemx-onnx-thread-options.patch'),('HoloMotion','holoretarget-23dof.patch')]:
        cwd=ROOT/'dependencies'/name
        file=ROOT/'patches'/patch
        already=subprocess.run(['git','apply','--reverse','--check',str(file)],cwd=cwd,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode==0
        if not already:run('git','apply','--check',file,cwd=cwd);run('git','apply',file,cwd=cwd)
    environment=ROOT/'gemx/.venv'
    run('uv','venv','--python','3.12',environment,'--allow-existing')
    python=environment/'bin/python'
    run('uv','pip','install','--python',python,'torch==2.10.0','--index-url','https://download.pytorch.org/whl/cu128')
    run('uv','pip','install','--python',python,'-r',ROOT/'requirements.txt')
    run('uv','pip','install','--python',python,'--no-deps','-e',ROOT/'dependencies/GEM-X')
    run(python,'-c',"from pathlib import Path; import imageio_ffmpeg; p=Path('.venv/bin/ffmpeg'); p.unlink(missing_ok=True); p.symlink_to(imageio_ffmpeg.get_ffmpeg_exe())",cwd=ROOT/'gemx')
    print('Environment ready. Prepare assets and weights using README.md, then run scripts/run.sh.')
