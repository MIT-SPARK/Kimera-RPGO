"""Result serialization and repeated use of the public RPGO runner."""

import json
from pathlib import Path

import _kimera_rpgo_bindings as rpgo
import pytest

DATA = Path(__file__).parents[2] / "tests" / "data"


def test_saved_weights_exclude_the_prior(tmp_path):
    runner = rpgo.Rpgo(rpgo.RpgoConfig(), False)
    runner.loadG2o(str(DATA / "test_2d.g2o"), False)
    runner.fixFirstPose(False)
    runner.run()
    output = tmp_path / "log.json"
    runner.writeLog(str(output))
    assert json.loads(output.read_text())["edge_weights"] == [1] * 9


def test_saved_weights_follow_serialized_pcm_edge_order(tmp_path):
    config = rpgo.RpgoConfig()
    config.use_pcm = True
    runner = rpgo.Rpgo(config, False)
    runner.loadG2o(str(DATA / "test_2d_robust.g2o"), False)
    runner.fixFirstPose(False)
    runner.run()
    graph = tmp_path / "result.g2o"
    output = tmp_path / "log.json"
    runner.writeResult(str(graph))
    runner.writeLog(str(output))
    edges = [
        line.split()
        for line in graph.read_text().splitlines()
        if line.startswith("EDGE")
    ]
    weights = json.loads(output.read_text())["edge_weights"]
    assert len(edges) == 12
    assert edges[9][1:3] == ["9", "0"]
    assert weights == pytest.approx([1] * 9 + [0, 1, 1])


def test_pcm_state_does_not_accumulate_across_runs():
    config = rpgo.RpgoConfig()
    config.use_pcm = True
    runner = rpgo.Rpgo(config, False)
    runner.loadG2o(str(DATA / "test_2d_robust.g2o"), False)
    runner.fixFirstPose(False)
    runner.run()
    assert runner.getInlierWeights() == pytest.approx([1] * 9 + [0, 1, 1, 1])
    runner.run()
    assert runner.getInlierWeights() == pytest.approx([1] * 9 + [0, 1, 1, 1])


def test_callback_can_be_replaced_after_clear():
    runner = rpgo.Rpgo(rpgo.RpgoConfig(), False)
    iterations = []
    runner.setIterationCallback(lambda i, before, after: iterations.append(after))
    runner.loadG2o(str(DATA / "test_2d.g2o"), False)
    runner.fixFirstPose(False)
    runner.run()
    assert iterations
    previous = len(iterations)
    runner.clear()
    runner.setIterationCallback(None)
    runner.loadG2o(str(DATA / "test_2d.g2o"), False)
    runner.fixFirstPose(False)
    runner.run()
    assert len(iterations) == previous
    assert len(runner.getInlierWeights()) == 10


def test_save_empty_graph_and_log_before_input(tmp_path):
    runner = rpgo.Rpgo(rpgo.RpgoConfig())
    output = tmp_path / "log.json"
    graph = tmp_path / "empty.g2o"
    runner.writeLog(str(output))
    runner.writeResult(str(graph))
    log = json.loads(output.read_text())
    assert log["#variables"] == log["#factors"] == log["#solver_factors"] == 0
    assert log["edge_weights"] == []
    assert graph.read_text() == ""


def test_new_input_invalidates_previous_weights(tmp_path):
    runner = rpgo.Rpgo(rpgo.RpgoConfig(), False)
    runner.loadG2o(str(DATA / "test_2d.g2o"), False)
    runner.fixFirstPose(False)
    runner.run()
    output = tmp_path / "log.json"
    runner.writeLog(str(output))
    assert json.loads(output.read_text())["edge_weights"] == [1] * 9
    runner.loadG2o(str(DATA / "test_2d.g2o"), False)
    runner.fixFirstPose(False)
    runner.writeLog(str(output))
    assert json.loads(output.read_text())["edge_weights"] is None
