# -*- coding: utf-8 -*-
"""
Direct launcher for Maya 2022-2027 Script Editor (no install required).

Usage in Maya Script Editor (Python tab):
    exec(open(r"<path-to-MayaAnimTools>/maya_ik_to_fk_tool/launch_in_maya.py", encoding="utf-8").read())
"""

import importlib
import os
import sys

if "__file__" in globals():
    _TOOL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _TOOL_ROOT not in sys.path:
        sys.path.insert(0, _TOOL_ROOT)

import maya_ik_to_fk_tool.ik_fk_math as _m1
import maya_ik_to_fk_tool.generic_rig_discovery as _m1a
import maya_ik_to_fk_tool.rig_profiles as _m1b
import maya_ik_to_fk_tool.fk_to_ik_solver as _m1c
import maya_ik_to_fk_tool.lz_rig_adapter as _m2
import maya_ik_to_fk_tool.ik_fk_ui as _m3

importlib.reload(_m1)
importlib.reload(_m1a)
importlib.reload(_m1b)
importlib.reload(_m1c)
importlib.reload(_m2)
importlib.reload(_m3)

_m3.show()
