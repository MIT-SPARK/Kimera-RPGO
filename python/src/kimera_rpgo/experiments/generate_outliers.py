import argparse
import random

import numpy as np

import kimera_rpgo.utils as utils


def generate_outlier_loop_closure(
    pose_graph: utils.Graph, is_3d: bool, covar: list
) -> utils.Edge:
    pose_nodes = []
    for node in pose_graph.nodes:
        if pose_graph.nodes[node].type != utils.NodeType.POSE:
            continue

        pose_nodes.append(node)

    if not pose_nodes:
        raise ValueError("Loop-closure generation requires pose nodes")

    first = min(pose_nodes)
    last = max(pose_nodes)
    sources = [key for key in pose_nodes if key - first >= 2 or last - key >= 2]
    if not sources:
        raise ValueError("Loop-closure generation requires nonadjacent poses")

    from_node = random.choice(sources)
    to_node = random.choice([key for key in pose_nodes if abs(key - from_node) >= 2])

    # generate edge
    if not is_3d:
        pose = utils.Pose2D.random()
    else:
        pose = utils.Pose3D.random()
    return utils.Edge(from_node, to_node, utils.EdgeType.LOOP_CLOSURE, pose, covar)


def generate_outlier_landmark_meas(
    pose_graph: utils.Graph, is_3d: bool, covar: list
) -> utils.Edge:
    inlier_edges = []
    for edge in pose_graph.edges:
        if edge.type == utils.EdgeType.LANDMARK:
            inlier_edges.append(edge)

    # sample random edge to base off of
    rand_edge = random.choice(inlier_edges).copy()
    if not is_3d:
        rand_edge.pose.x *= random.uniform(1.5, 5.0)
        rand_edge.pose.y *= random.uniform(1.5, 5.0)
    else:
        rand_edge.pose.t *= np.random.uniform(low=1.5, high=5.0, size=3)
    return rand_edge


def add_outliers(pose_graph: utils.Graph, ratio: float, is_3d: bool) -> utils.Graph:
    if not np.isfinite(ratio) or ratio < 0:
        raise ValueError("Outlier ratio must be finite and nonnegative")

    # Count number of loop closures (non-seq pose-pose)
    # Count number of landmark measurements (pose-landmark)
    # And generate outliers for each based on ratio
    loop_closures = 0
    landmark_meas = 0

    lc_covar = None
    ldmk_covar = None

    for edge in pose_graph.edges:
        if edge.type == utils.EdgeType.LOOP_CLOSURE:
            loop_closures += 1
            lc_covar = edge.covar
        if edge.type == utils.EdgeType.LANDMARK:
            landmark_meas += 1
            ldmk_covar = edge.covar

    outlier_loop_closures = int(loop_closures * ratio)
    outlier_landmark_meas = int(landmark_meas * ratio)

    outlier_pose_graph = pose_graph.copy()
    for i in range(outlier_loop_closures):
        outlier_pose_graph.add_edge(
            generate_outlier_loop_closure(pose_graph, is_3d, lc_covar)
        )

    for i in range(outlier_landmark_meas):
        outlier_pose_graph.add_edge(
            generate_outlier_landmark_meas(pose_graph, is_3d, ldmk_covar)
        )

    return outlier_pose_graph


def main():
    parser = argparse.ArgumentParser(description="Generate new G2O with outliers")
    parser.add_argument("input", help="input g2o file")
    parser.add_argument("output", help="output g2o file")
    parser.add_argument("--ratio", type=float, default=0.5)
    parser.add_argument("--is_3d", action="store_true")
    parser.add_argument("--is_2d", dest="is_3d", action="store_false")
    parser.set_defaults(is_3d=False)
    args = parser.parse_args()

    pose_graph = utils.read_pose_graph_from_g2o(args.input, args.is_3d)
    corrupted_pose_graph = add_outliers(pose_graph, args.ratio, args.is_3d)

    corrupted_pose_graph.write_to_g2o(args.output, args.is_3d)


if __name__ == "__main__":
    main()
