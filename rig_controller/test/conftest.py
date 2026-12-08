"""
Shared fixtures for the rig_controller tests.

ladertanken_yaml: the ladertanken limits worked out from wavemakers.yaml by hand, so tests that
check the code's conversion or its printed limits follow the yaml when the limits change (C1,
2026-12-08) instead of holding a copy of today's numbers. Whether the yaml's limits suit the
lab's waves is a separate test (TODO T4).
"""

import pathlib
from types import SimpleNamespace

import pytest
import yaml

WAVEMAKERS = pathlib.Path(__file__).resolve().parents[2] / 'wavemaker_bringup' / 'config' / 'wavemakers.yaml'


@pytest.fixture
def ladertanken_yaml():
    """
    The ladertanken limits from the yaml, by the controller's rule for an angular drive with the
    upright at 0 deg: metres = degrees x actuator_lead_m_per_degree, and m/s = rpm x 360 / 60 x
    the lead. Plain arithmetic on the yaml's numbers, not rig_limits, so it checks rig_limits.
    """
    with open(WAVEMAKERS) as file:
        params = yaml.safe_load(file)['/wavemakers/ladertanken/controller']['ros__parameters']
    lead = params['actuator_lead_m_per_degree']
    return SimpleNamespace(
        lead_m_per_degree=lead,
        max_position_deg=params['max_position_deg'],
        min_m=params['min_position_deg'] * lead,
        max_m=params['max_position_deg'] * lead,
        max_velocity_mps=params['max_velocity_rpm'] * 6.0 * lead,
    )
