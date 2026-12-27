"""Keep historical script commands and imports bound to the same implementation."""
from importlib import import_module
from pathlib import Path
import runpy
import sys


def redirect(name, target):
    root = str(Path(__file__).resolve().parents[1])
    if root not in sys.path:
        sys.path.insert(0, root)
    # Legacy scripts also imported bridge and executor modules by their short names.
    for relative in ('src/algorithm_framework/ds_navigation_executor',
                     'src/simulation_integration/huananhu_sim_bridge/scripts'):
        directory = str(Path(root) / relative)
        if directory not in sys.path:
            sys.path.insert(0, directory)
    if name == '__main__':
        runpy.run_module(target, run_name='__main__', alter_sys=True)
    else:
        sys.modules[name] = import_module(target)
