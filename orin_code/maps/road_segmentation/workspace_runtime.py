"""Keep this task's temporary files and caches inside its own workspace."""
import os
import sys
from pathlib import Path


def activate():
    root=Path(__file__).resolve().parent
    cache=root/'.cache'
    locations={'TMPDIR':'tmp','TMP':'tmp','TEMP':'tmp',
               'XDG_CACHE_HOME':'xdg','MPLCONFIGDIR':'matplotlib',
               'ROS_HOME':'ros','ROS_LOG_DIR':'ros/log',
               'TORCH_HOME':'torch','HF_HOME':'huggingface',
               'NUMBA_CACHE_DIR':'numba'}
    for variable,relative in locations.items():
        directory=cache/relative
        directory.mkdir(parents=True,exist_ok=True)
        os.environ[variable]=str(directory)
    sys.dont_write_bytecode=True
    os.environ['PYTHONDONTWRITEBYTECODE']='1'
    os.environ['CUDA_VISIBLE_DEVICES']=''
    import tempfile
    tempfile.tempdir=str(cache/'tmp')
    return root
