#!/usr/bin/env python3
"""Analyze pickup trial logs from the repo: python3 tools/analyze_trials.py.

Same as `ros2 run trash_vision analyze_trials`; needs only the repo, no ROS.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'trash_vision'))

from trash_vision.analyze_trials import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main())
