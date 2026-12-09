"""Train NeuPAN's DUNE model for a robot body: train_dune.py <training yaml> (README)."""

from __future__ import annotations

import os
import sys
import time

# NeuPAN saves checkpoints under sys.path[0]/model/<model_name>: make that this directory
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    from neupan import neupan
except ImportError:  # optional: installed with pip (README, Install)
    neupan = None

if __name__ == '__main__':
    if neupan is None:
        sys.exit('NeuPAN is not installed: see the dharma_neupan README (Install)')
    t0 = time.time()
    planner = neupan.init_from_yaml(os.path.abspath(sys.argv[1]))
    planner.train_dune()
    print(f'TRAIN_WALL_SEC {time.time() - t0:.1f}')
