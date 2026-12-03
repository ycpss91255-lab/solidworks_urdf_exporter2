"""Run a sw2robot source tree with an installed dependency folder.

    SW2R_LIB=<folder with the installed deps>  (site dir, e.g. the bundle's lib/)
    SW2R_SRC=<sw2robot source checkout>         (default: the repo this file is in)
    python run_up.py <module or script.py> [args...]
"""
import os
import runpy
import site
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if os.environ.get("SW2R_LIB"):
    site.addsitedir(os.environ["SW2R_LIB"])
sys.path.insert(0, os.environ.get("SW2R_SRC",
                                  os.path.dirname(os.path.dirname(HERE))))
module = sys.argv[1]
sys.argv = [module] + sys.argv[2:]
if module.endswith(".py"):
    sys.path.insert(0, os.path.dirname(os.path.abspath(module)))
    runpy.run_path(module, run_name="__main__")
else:
    runpy.run_module(module, run_name="__main__", alter_sys=True)
