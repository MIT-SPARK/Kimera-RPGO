"""Metrics for experiments with synthetic outliers appended to reference edges."""

import numpy as np

from kimera_rpgo import utils
from kimera_rpgo.experiments.utils import reference_inliers


def compute_rmse(gt_pg, res_pg):
    errors = []
    for key, node in gt_pg.nodes.items():
        if node.type != utils.NodeType.POSE:
            continue

        if key not in res_pg.nodes:
            raise ValueError(f"Result is missing reference pose {key}")

        delta = node.pose.trans() - res_pg.nodes[key].pose.trans()
        errors.append(float(delta @ delta))

    if not errors:
        raise ValueError("RMSE requires at least one reference pose")

    return float(np.sqrt(np.mean(errors)))


def compute_precision_recall(gt_pg, res_pg, log_json):
    weights = utils.edge_weights(res_pg, log_json)
    if not weights:
        raise ValueError("Precision and recall require at least one edge")

    inliers = reference_inliers(gt_pg, res_pg)
    true_positives = sum(
        not inlier and weight <= 0.5 for inlier, weight in zip(inliers, weights)
    )
    predicted = sum(weight <= 0.5 for weight in weights)
    outliers = sum(not inlier for inlier in inliers)
    precision = 100 * true_positives / predicted if predicted else 0.0
    recall = 100 * true_positives / outliers if outliers else 0.0
    return precision, recall
