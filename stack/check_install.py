"""Detect extension loader errors before Gymnasium can preload MuJoCo."""

from importlib import import_module

for name in ("robolab_bodies", "robotics_transport", "robolab_warehouse"):
    print("Imported", import_module(name).__name__)
