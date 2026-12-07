"""The stub product of the launch tests: its config/ is test/product/config."""

from __future__ import annotations

from pathlib import Path

PRODUCT = 'my_bringup'
PRODUCT_ROOT = Path(__file__).resolve().parents[1] / 'product'
# dharma_health's defaults as the stub share serves them (config/health_params.yaml).
HEALTH = {'sensors': {'topics': ['/livox/lidar:5.0', '/Odometry:8.0']}}
# dharma_sim's stack file, which sim() merges before the product's sim.yaml (stubs: empty).
SIM_STACK = ('dharma_sim', 'config', 'stack.yaml')
# A package launch file that starts nothing.
STUB = """from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription([])
"""
