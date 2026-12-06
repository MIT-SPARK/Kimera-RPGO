import argparse
import json
from pathlib import Path

import yaml
from tabulate import tabulate

import kimera_rpgo
from kimera_rpgo.experiments import metric_utils
from kimera_rpgo.experiments.utils import DataConfig, ExpConfig


class TableGenerator:
    def __init__(self, output_dir):
        self.datasets = []
        self.output_dir = Path(output_dir)
        self.configurations = []
        self.result_dirs = {}  # {config: path}

    @classmethod
    def from_yaml_list(cls, yaml_list: list[str], output_dir: str):
        c = cls(output_dir)
        for yaml_file in yaml_list:
            with open(yaml_file, "r") as stream:
                yaml_data = yaml.safe_load(stream)

                datasets = yaml_data["datasets"]
                for data in datasets:
                    data_conf = DataConfig.from_dict(data)
                    if data_conf not in c.datasets:
                        c.datasets.append(data_conf)

                configs = yaml_data["configs"]
                for conf in configs:
                    exp_config = ExpConfig.from_dict(conf)
                    c.configurations.append(exp_config)
                    c.result_dirs[exp_config] = yaml_data["output_dir"]

        return c

    def _result_metrics(self, dataset, config):
        directory = Path(self.result_dirs[config]) / dataset.name
        reference = kimera_rpgo.utils.read_pose_graph_from_g2o(
            directory / "result_gt.g2o", dataset.is_3d
        )
        result = kimera_rpgo.utils.read_pose_graph_from_g2o(
            directory / f"result_{config.name}.g2o", dataset.is_3d
        )
        with open(directory / f"log_{config.name}.json") as source:
            log = json.load(source)

        rmse = metric_utils.compute_rmse(reference, result)
        precision, recall = metric_utils.compute_precision_recall(
            reference, result, log
        )
        return rmse, precision, recall, log["elapsed_ms"]

    def generate_table(self) -> None:
        self.output_dir.mkdir(parents=True, exist_ok=True)
        for dataset in self.datasets:
            rows = [
                [config.pretty_name, *self._result_metrics(dataset, config)]
                for config in dict.fromkeys(self.configurations)
            ]
            table = tabulate(
                rows,
                headers=[
                    "Config",
                    "RMSE (m)",
                    "Precision (%)",
                    "Recall (%)",
                    "Time (ms)",
                ],
            )
            path = self.output_dir / f"table_{dataset.name}.txt"
            path.write_text(table)


def main():
    parser = argparse.ArgumentParser(description="Comparison Experiment")
    parser.add_argument(
        "config_dir", type=Path, help="Directory containing config yamls"
    )
    parser.add_argument("output_dir", help="Ouput directory")
    args = parser.parse_args()

    config_files = [
        path for path in args.config_dir.iterdir() if path.suffix == ".yaml"
    ]
    generator = TableGenerator.from_yaml_list(config_files, args.output_dir)
    generator.generate_table()


if __name__ == "__main__":
    main()
