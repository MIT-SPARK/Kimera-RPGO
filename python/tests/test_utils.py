"""Tests for kimera_rpgo.utils."""

import numpy as np
import pytest
from kimera_rpgo import utils


def make_graph():
    graph = utils.Graph()
    graph.add_node(utils.Node(0, utils.NodeType.POSE, utils.Pose2D(0, 0, 0)))
    graph.add_node(utils.Node(1, utils.NodeType.POSE, utils.Pose2D(1, 2, 0.3)))
    graph.add_edge(
        utils.Edge(
            0, 1, utils.EdgeType.ODOM, utils.Pose2D(1, 2, 0.3), [1, 0, 0, 1, 0, 1]
        )
    )
    return graph


def test_pose2_graph_round_trip(tmp_path):
    graph = make_graph()
    output = tmp_path / "graph.g2o"
    graph.write_to_g2o(output, False)
    parsed = utils.read_pose_graph_from_g2o(output, False)
    assert len(parsed.nodes) == 2
    assert len(parsed.edges) == 1
    np.testing.assert_allclose(parsed.nodes[1].pose.trans(), [1, 2])
    assert parsed.nodes[1].pose.theta == pytest.approx(0.3)
    assert parsed.edges[0].covar == [1, 0, 0, 1, 0, 1]


def test_pose3_graph_round_trip(tmp_path):
    matrix = np.array([[0, -1, 0, 1], [1, 0, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]])
    graph = utils.Graph()
    graph.add_node(
        utils.Node(0, utils.NodeType.POSE, utils.Pose3D.from_matrix(np.eye(4)))
    )
    graph.add_node(utils.Node(1, utils.NodeType.POSE, utils.Pose3D.from_matrix(matrix)))
    graph.add_edge(
        utils.Edge(
            0,
            1,
            utils.EdgeType.ODOM,
            utils.Pose3D.from_matrix(matrix),
            list(np.eye(6)[np.triu_indices(6)]),
        )
    )
    output = tmp_path / "graph.g2o"
    graph.write_to_g2o(output, True)
    parsed = utils.read_pose_graph_from_g2o(output, True)
    assert len(parsed.nodes) == 2
    assert len(parsed.edges) == 1
    np.testing.assert_allclose(parsed.nodes[1].pose.to_matrix(), matrix, atol=1e-12)
    np.testing.assert_allclose(parsed.edges[0].pose.to_matrix(), matrix, atol=1e-12)
    assert parsed.edges[0].covar == list(np.eye(6)[np.triu_indices(6)])


def test_graph_copy_owns_its_pose_and_measurement_data():
    graph = make_graph()
    copied = graph.copy()
    copied.nodes[1].pose.x = 7
    copied.edges[0].covar[0] = 9
    assert graph.nodes[1].pose.x == 1
    assert graph.edges[0].covar[0] == 1


def test_symbols_cover_unsigned_high_byte():
    for prefix in ["a", "\xff"]:
        key = utils.join_pg_key(prefix, (1 << 56) - 1)
        assert utils.split_pg_key(key) == (prefix, (1 << 56) - 1)

    with pytest.raises(ValueError):
        utils.join_pg_key("a", -1)


def test_graph_keys_must_be_integers():
    with pytest.raises(TypeError):
        utils.join_pg_key("a", 1.5)

    with pytest.raises(TypeError):
        utils.split_pg_key(1.5)


def test_missing_graph_is_reported(tmp_path):
    with pytest.raises(FileNotFoundError):
        utils.read_pose_graph_from_g2o(tmp_path / "missing", False)


def test_incomplete_vertex_reports_line_number(tmp_path):
    source = tmp_path / "bad.g2o"
    source.write_text("VERTEX_SE2 0 0\n")
    with pytest.raises(ValueError, match=":1:"):
        utils.read_pose_graph_from_g2o(source, False)


def test_edges_require_existing_vertices(tmp_path):
    source = tmp_path / "bad.g2o"
    source.write_text("VERTEX_SE2 0 0 0 0\nEDGE_SE2 0 1 0 0 0 1 0 0 1 0 1\n")
    with pytest.raises(ValueError, match="missing vertex"):
        utils.read_pose_graph_from_g2o(source, False)


def test_aligned_weights_require_completed_matching_results():
    graph = make_graph()
    assert utils.edge_weights(graph, {"edge_weights": [0.25]}) == [0.25]
    for log in [{}, {"edge_weights": []}, {"edge_weights": [float("nan")]}]:
        with pytest.raises(ValueError):
            utils.edge_weights(graph, log)
