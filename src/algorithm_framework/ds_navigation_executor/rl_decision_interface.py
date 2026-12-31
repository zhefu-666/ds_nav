"""Compatibility import for the former navigation executor policy interface."""
from pathlib import Path
import sys

root = str(Path(__file__).resolve().parents[3])
if root not in sys.path:
    sys.path.insert(0, root)
from learning import decision_interface

sys.modules[__name__] = decision_interface
