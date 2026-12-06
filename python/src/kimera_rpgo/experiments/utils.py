"""Configuration and factor labels shared by experiment tools."""

from dataclasses import dataclass, fields

import kimera_rpgo as rpgo
from kimera_rpgo import utils
from kimera_rpgo.config_utils import cost_from_str


@dataclass(frozen=True)
class DataConfig:
    name: str
    pretty_name: str
    outlier_g2o: str
    is_3d: bool = False
    no_outlier_g2o: str | None = None
    gt_g2o: str | None = None
    outlier_threshold: float | None = None
    pcd_dir: str | None = None
    corrupted_odom: tuple[int, ...] = ()

    @classmethod
    def from_dict(cls, data):
        values = {f.name: data[f.name] for f in fields(cls) if f.name in data}
        values["pretty_name"] = data.get("print", data["name"])
        values["corrupted_odom"] = tuple(data.get("corrupted_odom") or ())
        return cls(**values)


@dataclass(frozen=True)
class ExpConfig:
    name: str
    pretty_name: str
    robust_cost: str = "none"
    solver_type: str = "least_squares"
    use_gnc: bool = False
    gnc_barcsq: float = 0.0
    gnc_cost: str = "tls"
    use_pcm: bool = False
    pcm_trans_threshold: float = 0.1
    pcm_rot_threshold: float = 0.01
    max_iterations: int = 1000
    relative_error_tol: float = 1e-8
    absolute_error_tol: float = 1e-8
    error_tol: float = 0.0

    @classmethod
    def from_dict(cls, data):
        values = {f.name: data[f.name] for f in fields(cls) if f.name in data}
        values["pretty_name"] = data.get("print", data["name"])
        if values.get("use_gnc"):
            values["gnc_cost"] = data.get("gnc_cost", data.get("robust_cost", "tls"))
            values["robust_cost"] = "none"
        return cls(**values)


def make_rpgo_config(experiment, dataset=None):
    config = rpgo.RpgoConfig()
    if experiment.solver_type == "gradient":
        config.solver_type = rpgo.SolverType.GRADIENT
        optimizer = config.solver_config.gradient.optimizer
    elif experiment.solver_type == "least_squares":
        optimizer = config.solver_config.levenberg_marquardt.optimizer
    else:
        raise ValueError(f"Unknown solver type: {experiment.solver_type}")

    optimizer.max_iterations = experiment.max_iterations
    optimizer.relative_error_tol = experiment.relative_error_tol
    optimizer.absolute_error_tol = experiment.absolute_error_tol
    optimizer.error_tol = experiment.error_tol

    config.solver_config.use_gnc = experiment.use_gnc
    if experiment.use_gnc:
        config.solver_config.gnc_params.barc_sq = experiment.gnc_barcsq
        config.solver_config.gnc_params.robust_cost = cost_from_str(experiment.gnc_cost)

    config.loss_type = cost_from_str(experiment.robust_cost)
    config.use_pcm = experiment.use_pcm
    config.pcm_config.metric_type = rpgo.PcmMetricType.COVARIANCE
    config.pcm_config.trans_threshold = experiment.pcm_trans_threshold
    config.pcm_config.rot_threshold = experiment.pcm_rot_threshold

    if dataset is not None and dataset.outlier_threshold is not None:
        config.loss_threshold_c = dataset.outlier_threshold
        config.solver_config.gnc_params.barc_sq = dataset.outlier_threshold**2
        config.pcm_config.mahalanobis_threshold = dataset.outlier_threshold
    return config


def reference_inliers(reference, result):
    """Experiments append synthetic outliers after the reference edges."""
    count = len(reference.edges)
    if count > len(result.edges):
        raise ValueError("Reference has more edges than the result")

    for expected, actual in zip(reference.edges, result.edges):
        if (expected.key_from, expected.key_to, expected.type) != (
            actual.key_from,
            actual.key_to,
            actual.type,
        ):
            raise ValueError("Reference edges must precede synthetic outliers")

    return [index < count for index in range(len(result.edges))]


def label_factors(robust_cost, gt_pg, res_pg, log_json):
    cutoffs = {"huber": 1 - 1e-3, "tls": 1 - 1e-3, "none": 1 - 1e-3, "gm": 0.25}
    if robust_cost not in cutoffs:
        raise ValueError(f"Unsupported labeling cost: {robust_cost}")

    weights = utils.edge_weights(res_pg, log_json)
    for edge, weight, inlier in zip(
        res_pg.edges, weights, reference_inliers(gt_pg, res_pg)
    ):
        if inlier:
            edge.debug = (
                utils.DebugType.TRUE_NEGATIVE
                if weight > cutoffs[robust_cost]
                else utils.DebugType.FALSE_POSITIVE
            )
        else:
            edge.debug = (
                utils.DebugType.FALSE_NEGATIVE
                if weight > cutoffs[robust_cost]
                else utils.DebugType.TRUE_POSITIVE
            )
