#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Johns Hopkins University
"""Start the dVRK Isaac Sim simulator node."""

import sys
from dvrk_isaac_sim.node import main

if __name__ == "__main__":
    sys.exit(main())
