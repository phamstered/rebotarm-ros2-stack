#!/usr/bin/env python3
"""Run a complete isolated B601 regression, using the same production JTC path."""
import sys
import smoke_gravity_controller


if __name__ == '__main__':
    if '--full' not in sys.argv:
        sys.argv.append('--full')
    smoke_gravity_controller.main()
