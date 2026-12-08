#!/usr/bin/env python3
"""Compatibility entry point for the public MORLA MuJoCo scene builder."""
from morla_runtime.composable_scene import build_scene, main

__all__ = ["build_scene", "main"]

if __name__ == "__main__":
    main()
