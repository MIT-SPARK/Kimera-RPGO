import json
from pathlib import Path

import pytest
import yaml
from kimera_rpgo import utils
from kimera_rpgo.experiments.comparison_experiment import (
    ComparisonExperiment,
    ComparisonExperimentConfig,
)
from kimera_rpgo.experiments.utils import DataConfig, ExpConfig

DATA = Path(__file__).parents[2] / "tests" / "data" / "test_2d.g2o"


@pytest.mark.parametrize("use_pcm", [False, True])
def test_comparison_saves_completed_graphs(use_pcm, tmp_path):
    source = tmp_path / "experiment.yaml"
    source.write_text(
        yaml.safe_dump(
            {
                "datasets": [
                    {
                        "name": "tiny",
                        "outlier_g2o": str(DATA),
                        "no_outlier_g2o": str(DATA),
                    }
                ],
                "configs": [{"name": "lm", "use_pcm": use_pcm}],
                "output_dir": str(tmp_path),
                "generate_plot": False,
            }
        )
    )
    config = ComparisonExperimentConfig.from_yaml(source)
    experiment = ComparisonExperiment(config)
    experiment.generate_reference()
    experiment.run()
    result = utils.read_pose_graph_from_g2o(tmp_path / "tiny/result_lm.g2o", False)
    log = json.loads((tmp_path / "tiny/log_lm.json").read_text())
    assert len(result.nodes) == 10
    assert result.nodes[9].pose.x == pytest.approx(9, abs=1e-3)
    assert log["edge_weights"] == pytest.approx([1] * 9)
    reference = utils.read_pose_graph_from_g2o(tmp_path / "tiny/result_gt.g2o", False)
    assert reference.nodes[9].pose.x == pytest.approx(9, abs=1e-3)


def test_comparison_records_iteration_errors(tmp_path):
    dataset = DataConfig("tiny", "Tiny", str(DATA))
    config = ComparisonExperimentConfig(
        datasets=[dataset],
        output_dir=str(tmp_path),
        configurations=[ExpConfig("lm", "LM")],
    )
    experiment = ComparisonExperiment(config)
    experiment.run()
    log = json.loads((tmp_path / "tiny/log_lm.json").read_text())
    assert log["iterations"]
    assert log["iterations"][-1][2] < log["iterations"][0][1]
