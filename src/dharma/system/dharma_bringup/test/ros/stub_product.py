"""The stub product of the launch tests: its config/ is test/product/config."""

from __future__ import annotations

from pathlib import Path

PRODUCT = 'my_bringup'
PRODUCT_ROOT = Path(__file__).resolve().parents[1] / 'product'
# dharma_health's defaults as the stub share serves them (config/health_params.yaml).
HEALTH = {'sensors': {'topics': ['/livox/lidar:5.0', '/Odometry:8.0']}}
# A package launch file that starts nothing.
STUB = """from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription([])
"""
