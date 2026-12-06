import argparse
import json
import shutil
from dataclasses import dataclass, field
from pathlib import Path

import yaml
from matplotlib import pyplot as plt

import kimera_rpgo
from kimera_rpgo.experiments import viz_g2o
from kimera_rpgo.experiments.utils import (
    DataConfig,
    ExpConfig,
    label_factors,
    make_rpgo_config,
)

color_mapping = {
    kimera_rpgo.utils.NodeType.POSE: "black",
    kimera_rpgo.utils.NodeType.LANDMARK: "black",
    kimera_rpgo.utils.EdgeType.ODOM: "black",
    kimera_rpgo.utils.EdgeType.LANDMARK: "gray",
    kimera_rpgo.utils.EdgeType.LOOP_CLOSURE: "gray",
    kimera_rpgo.utils.DebugType.FALSE_POSITIVE: "blue",
    kimera_rpgo.utils.DebugType.FALSE_NEGATIVE: "red",
}


@dataclass
class ComparisonExperimentConfig:
    datasets: list[DataConfig] = field(default_factory=list)
    output_dir: str | None = None
    generate_plot: bool = True
    configurations: list[ExpConfig] = field(default_factory=list)
    save_separate: bool = False

    @classmethod
    def from_yaml(cls, yaml_file: str):
        with open(yaml_file) as stream:
            data = yaml.safe_load(stream)

        return cls(
            datasets=[DataConfig.from_dict(item) for item in data["datasets"]],
            output_dir=data["output_dir"],
            configurations=[ExpConfig.from_dict(item) for item in data["configs"]],
            generate_plot=data.get("generate_plot", True),
            save_separate=data.get("save_separate", False),
        )


class ComparisonExperiment:
    def __init__(self, config: ComparisonExperimentConfig) -> None:
        self.config = config

    def generate_reference(self) -> None:
        print("Generate references...")
        # Run outlier free g2o with least squares to generate reference results
        for dataset in self.config.datasets:
            print(f"Generating reference result... Dataset: {dataset.pretty_name}")
            label_dir = Path(self.config.output_dir) / dataset.name
            label_dir.mkdir(parents=True, exist_ok=True)
            gt_g2o = label_dir / "result_gt.g2o"
            if gt_g2o.exists():
                continue

            # If ground truth provided, directly use as gt
            if dataset.gt_g2o:
                shutil.copyfile(dataset.gt_g2o, gt_g2o)
                continue

            config = kimera_rpgo.RpgoConfig()
            config.solver_type = kimera_rpgo.SolverType.LEAST_SQUARES
            if dataset.no_outlier_g2o is None:
                raise ValueError(
                    f"Dataset {dataset.name} needs gt_g2o or no_outlier_g2o"
                )

            runner = kimera_rpgo.Rpgo(config)
            runner.loadG2o(dataset.no_outlier_g2o, dataset.is_3d)
            runner.fixFirstPose(dataset.is_3d)
            runner.run()
            runner.writeResult(str(gt_g2o))

    def run(self) -> None:
        print("Run experiments...")
        # Run experiments
        for dataset in self.config.datasets:
            for conf in self.config.configurations:
                print(
                    f"Running experiment... Dataset: {dataset.pretty_name} Config: {conf.pretty_name}"
                )
                # Setup RPGO and run
                label_dir = Path(self.config.output_dir) / dataset.name
                label_dir.mkdir(parents=True, exist_ok=True)
                result_g2o = label_dir / f"result_{conf.name}.g2o"
                log_file = label_dir / f"log_{conf.name}.json"
                if result_g2o.exists() and log_file.exists():
                    continue

                config = make_rpgo_config(conf, dataset)
                runner = kimera_rpgo.Rpgo(config)
                runner.loadG2o(dataset.outlier_g2o, dataset.is_3d)
                runner.fixFirstPose(dataset.is_3d)
                if dataset.corrupted_odom is not None:
                    for idx in dataset.corrupted_odom:
                        runner.setCorruptedOdom(idx)
                iterations = []
                runner.setIterationCallback(
                    lambda iteration, before, after: iterations.append(
                        [iteration, before, after]
                    )
                )
                runner.run()
                runner.writeResult(str(result_g2o))
                runner.writeLog(str(log_file))
                with open(log_file) as source:
                    log = json.load(source)

                log["iterations"] = iterations
                with open(log_file, "w") as output:
                    json.dump(log, output)

    def _plot_result(self, axes, dataset, experiment=None):
        directory = Path(self.config.output_dir) / dataset.name
        name = experiment.name if experiment is not None else "gt"
        result = kimera_rpgo.utils.read_pose_graph_from_g2o(
            directory / f"result_{name}.g2o", dataset.is_3d
        )
        if experiment is not None:
            reference = kimera_rpgo.utils.read_pose_graph_from_g2o(
                directory / "result_gt.g2o", dataset.is_3d
            )
            with open(directory / f"log_{name}.json") as source:
                log = json.load(source)

            label_factors(experiment.robust_cost, reference, result, log)

        if dataset.is_3d:
            viz_g2o.visualize_graph_3d(
                axes, result, color_mapping, topdown=True, pcd_dir=dataset.pcd_dir
            )
        else:
            viz_g2o.visualize_graph_2d(axes, result, color_mapping)
        axes.axis("equal")

    def plot(self) -> None:
        if not self.config.generate_plot:
            return

        rows = [None, *self.config.configurations]
        columns = len(self.config.datasets)
        figure = plt.figure(dpi=1200)
        for row, experiment in enumerate(rows):
            for column, dataset in enumerate(self.config.datasets):
                if self.config.save_separate:
                    axes = figure.add_subplot(1, 1, 1)
                else:
                    axes = figure.add_subplot(
                        len(rows), columns, row * columns + column + 1
                    )
                self._plot_result(axes, dataset, experiment)
                if self.config.save_separate:
                    name = experiment.name if experiment is not None else "gt"
                    figure.tight_layout()
                    figure.savefig(
                        Path(self.config.output_dir) / f"{dataset.name}_{name}.pdf",
                        bbox_inches="tight",
                    )
                    plt.close(figure)
                    figure = plt.figure(dpi=1200)
                else:
                    if row == 0:
                        axes.set_xlabel(dataset.pretty_name)
                        axes.xaxis.set_label_position("top")
                    if column == 0:
                        axes.set_ylabel(
                            experiment.pretty_name
                            if experiment is not None
                            else "Ground Truth"
                        )

        if self.config.save_separate:
            plt.close(figure)
            return

        figure.tight_layout()
        plt.show()

    def plot_log(self) -> None:
        figure, axes = plt.subplots()
        for dataset in self.config.datasets:
            for config in self.config.configurations:
                path = (
                    Path(self.config.output_dir)
                    / dataset.name
                    / f"log_{config.name}.json"
                )
                with open(path) as source:
                    iterations = json.load(source).get("iterations", [])

                axes.plot(
                    [row[2] for row in iterations],
                    label=f"{dataset.name}/{config.name}",
                )

        axes.set_xlabel("Iteration")
        axes.set_ylabel("Error")
        axes.legend()
        figure.tight_layout()
        plt.show()


def main():
    parser = argparse.ArgumentParser(description="Comparison Experiment")
    parser.add_argument("yaml", help="Experiment config yaml")
    parser.add_argument(
        "--plot_convergence", action="store_true", help="Plot convergence"
    )
    args = parser.parse_args()

    config = ComparisonExperimentConfig.from_yaml(args.yaml)
    experiment = ComparisonExperiment(config)
    experiment.generate_reference()
    experiment.run()
    experiment.plot()
    if args.plot_convergence:
        experiment.plot_log()


if __name__ == "__main__":
    main()
