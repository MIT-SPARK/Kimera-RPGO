import math

import pytest
from kimera_rpgo import utils
from kimera_rpgo.experiments import metric_utils


def test_rmse_uses_translation_errors_of_reference_poses():
    reference = utils.Graph()
    reference.add_node(utils.Node(0, utils.NodeType.POSE, utils.Pose2D(0, 0, 0)))
    reference.add_node(utils.Node(1, utils.NodeType.POSE, utils.Pose2D(1, 0, 0)))
    result = reference.copy()
    result.nodes[0].pose.x = 3
    result.nodes[1].pose.y = 4
    assert metric_utils.compute_rmse(reference, result) == pytest.approx(
        math.sqrt(12.5)
    )


def test_precision_and_recall_count_rejected_outliers():
    reference = utils.Graph()
    reference.add_edge(utils.Edge(0, 1, utils.EdgeType.ODOM, utils.Pose2D(1, 0, 0), []))
    result = reference.copy()
    result.add_edge(
        utils.Edge(1, 0, utils.EdgeType.LOOP_CLOSURE, utils.Pose2D(5, 0, 0), [])
    )
    result.add_edge(
        utils.Edge(1, 0, utils.EdgeType.LOOP_CLOSURE, utils.Pose2D(6, 0, 0), [])
    )
    log = {"edge_weights": [0, 0, 1]}
    assert metric_utils.compute_precision_recall(reference, result, log) == (50, 50)


def test_metrics_reject_empty_input():
    with pytest.raises(ValueError, match="reference pose"):
        metric_utils.compute_rmse(utils.Graph(), utils.Graph())

    with pytest.raises(ValueError, match="at least one edge"):
        metric_utils.compute_precision_recall(
            utils.Graph(), utils.Graph(), {"edge_weights": []}
        )
