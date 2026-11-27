#!/usr/bin/env python3
"""Execute the original tracker binary without starting the planning stack."""

import os
import sys


if __name__ == '__main__':
    os.execv(sys.argv[1], sys.argv[1:])
