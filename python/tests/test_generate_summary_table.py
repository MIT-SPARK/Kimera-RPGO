import json
import math
from pathlib import Path

import pytest
from kimera_rpgo import utils
from kimera_rpgo.experiments.generate_summary_table import TableGenerator
from kimera_rpgo.experiments.utils import DataConfig, ExpConfig

DATA = Path(__file__).parents[2] / "tests" / "data" / "test_2d.g2o"


def test_summary_contains_one_metric_row_per_configuration(tmp_path):
    directory = tmp_path / "tiny"
    directory.mkdir()
    reference = utils.read_pose_graph_from_g2o(DATA, False)
    result = reference.copy()
    result.nodes[9].pose.x += 3
    reference.write_to_g2o(directory / "result_gt.g2o", False)
    result.write_to_g2o(directory / "result_lm.g2o", False)
    (directory / "log_lm.json").write_text(
        json.dumps({"edge_weights": [1] * 9, "elapsed_ms": 123})
    )
    config = ExpConfig("lm", "LM")
    table = TableGenerator(str(tmp_path))
    table.datasets = [DataConfig("tiny", "Tiny", str(DATA))]
    table.configurations = [config, config]
    table.result_dirs[config] = str(tmp_path)
    table.generate_table()
    rows = (tmp_path / "table_tiny.txt").read_text().splitlines()[2:]
    assert len(rows) == 1
    row = rows[0].split()
    assert row[0] == "LM"
    assert [float(value) for value in row[1:]] == pytest.approx(
        [3 / math.sqrt(10), 0, 0, 123], rel=1e-5
    )
