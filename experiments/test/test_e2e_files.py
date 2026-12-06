"""e2e: the runs take the simulator's sites directory from the launch, no pin of their own."""

from __future__ import annotations

from pathlib import Path

E2E = Path(__file__).resolve().parents[1] / 'e2e'


def test_no_parameter_file_pins_the_sites_directory():
    assert not (E2E / 'sim_params.yaml').exists()


def test_the_scripts_do_not_restate_the_simulator_sites_directory():
    for name in ('run.sh', 'drive_route.py'):
        text = (E2E / name).read_text()
        assert '/tmp/dharma_sim' not in text, name
        assert 'sim_params' not in text, name
