"""pytest puts this directory on sys.path; node tests get a DDS domain of their own."""

from __future__ import annotations

import os
import random

# Other ROS processes on the machine (tests of other packages, a running robot) must not feed
# scans, TF or services into the in-process node tests.
if 'ROS_DOMAIN_ID' not in os.environ:
    os.environ['ROS_DOMAIN_ID'] = str(random.Random(os.getpid()).randint(1, 100))
