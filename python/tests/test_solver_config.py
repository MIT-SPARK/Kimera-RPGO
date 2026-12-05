"""Value configuration at the Python/C++ boundary."""

from pathlib import Path

import _kimera_rpgo_bindings as rpgo
import pytest

DATA = Path(__file__).parents[2] / "tests" / "data" / "test_2d.g2o"


def test_solver_owns_a_configuration_snapshot(tmp_path):
    config = rpgo.RpgoConfig()
    config.solver_config.levenberg_marquardt.optimizer.max_iterations = 0
    limited = rpgo.Rpgo(config)
    config.solver_config.levenberg_marquardt.optimizer.max_iterations = 100
    converged = rpgo.Rpgo(config)
    limited.loadG2o(str(DATA), False)
    limited.fixFirstPose(False)
    limited.run()
    limited_path = tmp_path / "limited.g2o"
    limited.writeResult(str(limited_path))
    converged.loadG2o(str(DATA), False)
    converged.fixFirstPose(False)
    converged.run()
    converged_path = tmp_path / "converged.g2o"
    converged.writeResult(str(converged_path))
    limited_vertices = {
        int(parts[1]): float(parts[2])
        for line in limited_path.read_text().splitlines()
        if (parts := line.split())[0] == "VERTEX_SE2"
    }
    converged_vertices = {
        int(parts[1]): float(parts[2])
        for line in converged_path.read_text().splitlines()
        if (parts := line.split())[0] == "VERTEX_SE2"
    }
    assert len(converged_vertices) == 10
    assert limited_vertices[9] == -1
    assert converged_vertices[9] == pytest.approx(9, abs=1e-3)


def test_gnc_configuration_assignment_copies_values():
    config = rpgo.SolverConfig()
    source = rpgo.GncParams()
    source.max_iterations = 43
    config.gnc_params = source
    source.max_iterations = 59
    assert config.gnc_params.max_iterations == 43
