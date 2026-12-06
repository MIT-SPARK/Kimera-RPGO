import argparse

import numpy as np

import kimera_rpgo.utils as utils


def add_corrupt_odom(pose_graph: utils.Graph, corrupt_odom_idx: int) -> utils.Graph:
    if not 0 <= corrupt_odom_idx < len(pose_graph.edges):
        raise ValueError("Corrupted odometry index is outside the graph")

    edge = pose_graph.edges[corrupt_odom_idx]
    if edge.type != utils.EdgeType.ODOM:
        raise ValueError("Selected edge is not odometry")

    corrupted = pose_graph.copy()
    edge = corrupted.edges[corrupt_odom_idx]
    if isinstance(edge.pose, utils.Pose2D):
        delta = utils.Pose2D.random(
            x_min=5.0,
            x_max=10.0,
            y_min=5.0,
            y_max=10.0,
            theta_min=0.5,
            theta_max=1.0,
        ).to_matrix()
    else:
        delta = utils.Pose3D.random(
            t_min=np.array([10, 10, 10]), t_max=np.array([20, 20, 20])
        ).to_matrix()

    edge.pose = type(edge.pose).from_matrix(edge.pose.to_matrix() @ delta)
    anchor = corrupted.nodes[edge.key_to].pose.to_matrix()
    transform = anchor @ delta @ np.linalg.inv(anchor)
    for key, node in corrupted.nodes.items():
        if node.type != utils.NodeType.POSE or key <= edge.key_from:
            continue

        node.pose = type(node.pose).from_matrix(transform @ node.pose.to_matrix())

    return corrupted


def main():
    parser = argparse.ArgumentParser(description="Generate perturbed pose graph")
    parser.add_argument("input", help="input g2o file")
    parser.add_argument("output", help="output g2o file")
    parser.add_argument("corrupt_odom_idx", type=int, help="index of odom to corrupt")
    parser.add_argument("--is_3d", action="store_true")
    parser.add_argument("--is_2d", dest="is_3d", action="store_false")
    parser.set_defaults(is_3d=False)
    args = parser.parse_args()

    pose_graph = utils.read_pose_graph_from_g2o(args.input, args.is_3d)
    corrupted_pose_graph = add_corrupt_odom(pose_graph, args.corrupt_odom_idx)

    corrupted_pose_graph.write_to_g2o(args.output, args.is_3d)


if __name__ == "__main__":
    main()
