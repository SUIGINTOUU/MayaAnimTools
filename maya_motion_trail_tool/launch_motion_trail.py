# -*- coding: utf-8 -*-
"""
Direct launcher for Maya 2022-2027 Script Editor (no install required).

Usage in Maya Script Editor (Python tab):
    exec(open(r"<path-to-MayaAnimTools>/maya_motion_trail_tool/launch_motion_trail.py", encoding="utf-8").read())
"""

import importlib
import os
import sys

if "__file__" in globals():
    _TOOL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _TOOL_ROOT not in sys.path:
        sys.path.insert(0, _TOOL_ROOT)

import maya_motion_trail_tool.fast_eval_graph as _mt0
import maya_motion_trail_tool.motion_trail_core as _mt1
import maya_motion_trail_tool.motion_trail_ui as _mt2

importlib.reload(_mt0)
importlib.reload(_mt1)
importlib.reload(_mt2)

_mt2.show()
