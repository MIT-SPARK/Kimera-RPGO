import pytest
from kimera_rpgo import utils
from kimera_rpgo.experiments.add_corrupt_odometry import add_corrupt_odom


def test_corruption_does_not_depend_on_vertex_order(monkeypatch):
    graph = utils.Graph()
    graph.add_node(utils.Node(2, utils.NodeType.POSE, utils.Pose2D(2, 0, 0)))
    graph.add_node(utils.Node(1, utils.NodeType.POSE, utils.Pose2D(1, 0, 0)))
    graph.add_node(utils.Node(0, utils.NodeType.POSE, utils.Pose2D(0, 0, 0)))
    graph.add_edge(utils.Edge(0, 1, utils.EdgeType.ODOM, utils.Pose2D(1, 0, 0), []))
    monkeypatch.setattr(utils.Pose2D, "random", lambda **kwargs: utils.Pose2D(5, 0, 0))
    corrupted = add_corrupt_odom(graph, 0)
    assert corrupted.edges[0].pose.x == pytest.approx(6)
    assert corrupted.nodes[1].pose.x == pytest.approx(6)
    assert corrupted.nodes[2].pose.x == pytest.approx(7)
    assert graph.nodes[1].pose.x == 1
    assert graph.edges[0].pose.x == 1
