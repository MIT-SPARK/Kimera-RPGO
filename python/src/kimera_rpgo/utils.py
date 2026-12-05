import math
import random
from copy import deepcopy
from enum import Enum
from operator import index

import numpy as np
from scipy.spatial.transform import Rotation as Rot

# GTSAM symbols reserve the high byte for the character and 56 bits for the index.
indexBits = 56
indexMask = (1 << indexBits) - 1
chrMask = 0xFF << indexBits


def split_pg_key(pg_key):
    key = index(pg_key)
    if not 0 <= key < (1 << 64):
        raise ValueError("Graph key must be an unsigned 64-bit integer")

    return chr(key >> indexBits), key & indexMask


def join_pg_key(c_, j_):
    j_ = index(j_)
    if len(c_) != 1 or ord(c_) > 255 or not 0 <= j_ <= indexMask:
        raise ValueError("Graph symbols require one byte and a 56-bit index")

    return (ord(c_) << indexBits) | j_


class NodeType(Enum):
    POSE = 0
    LANDMARK = 1


class EdgeType(Enum):
    ODOM = 0
    LOOP_CLOSURE = 1
    LANDMARK = 2
    ASSOCIATION = 3


class DebugType(Enum):  # extra visualization type TODO(Yun) re-evaluate
    UNKNOWN = 0
    TRUE_POSITIVE = 1
    TRUE_NEGATIVE = 2
    FALSE_POSITIVE = 3
    FALSE_NEGATIVE = 4


class Pose2D:
    def __init__(self, *args):
        if len(args) == 3:
            self.x, self.y, self.theta = args[0], args[1], args[2]

        if len(args) == 1:
            # parse g2o line
            if args[0].startswith("VERTEX"):
                entries = args[0].split()
                self.x = float(entries[2])
                self.y = float(entries[3])
                if len(entries) == 5:
                    self.theta = float(entries[4])
                else:
                    self.theta = 0
            elif args[0].startswith("EDGE"):
                entries = args[0].split()
                self.x = float(entries[3])
                self.y = float(entries[4])
                if len(entries) == 12:
                    self.theta = float(entries[5])
                else:
                    self.theta = 0
            else:
                raise ValueError("Unknown pose type from g2o string")

        elif len(args) != 3:
            raise ValueError("Pose2D expects x, y, theta or a G2O record")

    @classmethod
    def random(
        cls,
        x_min=-1e04,
        x_max=1e04,
        y_min=-1e04,
        y_max=1e04,
        theta_min=-3.14,
        theta_max=3.14,
    ):
        x = random.uniform(x_min, x_max)
        y = random.uniform(y_min, y_max)
        theta = random.uniform(theta_min, theta_max)
        return cls(x, y, theta)

    @classmethod
    def from_matrix(cls, matrix):
        x = matrix[0, 2]
        y = matrix[1, 2]
        theta = math.atan2(matrix[1, 0], matrix[0, 0])
        return cls(x, y, theta)

    def trans(self):
        return np.array([self.x, self.y])

    def to_matrix(self):
        T = np.eye(3)
        T[0:2, 2] = np.array([self.x, self.y])
        T[0:2, 0:2] = np.array(
            [
                [np.cos(self.theta), -np.sin(self.theta)],
                [np.sin(self.theta), np.cos(self.theta)],
            ]
        )
        return T

    def transform(self, T):
        T_original = self.to_matrix()
        T_new = T @ T_original
        return self.from_matrix(T_new)


class Pose3D:
    def __init__(self, *args):
        if len(args) == 2:
            self.t, self.R = args[0], args[1]

        if len(args) == 1:
            # parse g2o line
            if args[0].startswith("VERTEX"):
                entries = args[0].split()
                self.t = np.array([float(e) for e in entries[2:5]])
                if len(entries) == 9:
                    quat = np.array([float(e) for e in entries[5:9]])
                    self.R = Rot.from_quat(quat)
                else:
                    self.R = Rot.from_quat([0, 0, 0, 1])
            elif args[0].startswith("EDGE"):
                entries = args[0].split()
                self.t = np.array([float(e) for e in entries[3:6]])
                if len(entries) == 31:
                    quat = np.array([float(e) for e in entries[6:10]])
                    self.R = Rot.from_quat(quat)
                else:
                    self.R = Rot.from_quat([0, 0, 0, 1])

            else:
                raise ValueError("Unknown pose type from g2o string")

        elif len(args) != 2:
            raise ValueError("Pose3D expects translation and rotation or a G2O record")

    @classmethod
    def random(
        cls,
        t_min=np.array([-100, -100, -100]),
        t_max=np.array([100, 100, 100]),
        identity_rot=False,
    ):
        t = np.random.uniform(t_min, t_max)
        if identity_rot:
            R = Rot.identity()
        else:
            R = Rot.random()

        return cls(t, R)

    @classmethod
    def from_matrix(cls, matrix):
        t = matrix[0:3, 3]
        R = Rot.from_matrix(matrix[0:3, 0:3])
        return cls(t, R)

    def trans(self):
        return self.t

    def to_matrix(self):
        T = np.eye(4)
        T[0:3, 3] = self.t
        T[0:3, 0:3] = self.R.as_matrix()
        return T

    def transform(self, T):
        T_original = self.to_matrix()
        T_new = T @ T_original
        return self.from_matrix(T_new)


class Node:
    def __init__(self, key, node_type, pose):
        self.key = key
        self.type = node_type
        self.pose = pose

    def copy(self):
        return deepcopy(self)

    def g2o_str_2d(self):
        entries = []
        if self.type == NodeType.POSE:
            entries.append("VERTEX_SE2")
        elif self.type == NodeType.LANDMARK:
            entries.append("VERTEX_XY")
        else:
            raise ValueError("Unhandled node type when writing to g2o")

        entries.append(str(self.key))
        entries.append(str(self.pose.x))
        entries.append(str(self.pose.y))
        if self.type == NodeType.POSE:
            entries.append(str(self.pose.theta))

        return " ".join(entries)

    def g2o_str_3d(self):
        entries = []
        if self.type == NodeType.POSE:
            entries.append("VERTEX_SE3:QUAT")
        elif self.type == NodeType.LANDMARK:
            entries.append("VERTEX_TRACKXYZ")
        else:
            raise ValueError("Unhandled node type when writing to g2o")

        entries.append(str(self.key))
        entries.extend([str(self.pose.t[i]) for i in range(3)])
        if self.type == NodeType.POSE:
            quat = self.pose.R.as_quat()
            entries.extend([str(quat[i]) for i in range(4)])

        return " ".join(entries)


class Edge:
    def __init__(
        self, key_from, key_to, edge_type, pose, covar, debug=DebugType.UNKNOWN
    ):
        self.key_from = key_from
        self.key_to = key_to
        self.type = edge_type
        self.pose = pose
        self.covar = covar
        self.debug = debug

    def copy(self):
        return deepcopy(self)

    def g2o_str_2d(self):
        entries = []
        if self.type == EdgeType.ODOM or self.type == EdgeType.LOOP_CLOSURE:
            entries.append("EDGE_SE2")
        elif self.type == EdgeType.LANDMARK:
            entries.append("EDGE_SE2_XY")
        else:
            raise ValueError("Unhandled edge type when writing to g2o")

        entries.append(str(self.key_from))
        entries.append(str(self.key_to))
        entries.append(str(self.pose.x))
        entries.append(str(self.pose.y))
        if self.type != EdgeType.LANDMARK:
            entries.append(str(self.pose.theta))

        entries.extend([str(c) for c in self.covar])
        return " ".join(entries)

    def g2o_str_3d(self):
        entries = []
        if self.type == EdgeType.ODOM or self.type == EdgeType.LOOP_CLOSURE:
            entries.append("EDGE_SE3:QUAT")
        elif self.type == EdgeType.LANDMARK:
            entries.append("EDGE_SE3_TRACKXYZ")
        else:
            raise ValueError("Unhandled edge type when writing to g2o")

        entries.append(str(self.key_from))
        entries.append(str(self.key_to))
        entries.extend([str(self.pose.t[i]) for i in range(3)])
        if self.type != EdgeType.LANDMARK:
            quat = self.pose.R.as_quat()
            entries.extend([str(quat[i]) for i in range(4)])

        entries.extend([str(c) for c in self.covar])
        return " ".join(entries)


class Graph:
    def __init__(self):
        self.nodes = {}
        self.edges = []

    def add_node(self, node):
        self.nodes[node.key] = node

    def add_edge(self, edge):
        self.edges.append(edge)

    def write_to_g2o(self, g2o_file, is_3d):
        with open(g2o_file, "w") as output:
            for node in self.nodes.values():
                record = node.g2o_str_3d() if is_3d else node.g2o_str_2d()
                output.write(record + "\n")

            for edge in self.edges:
                record = edge.g2o_str_3d() if is_3d else edge.g2o_str_2d()
                output.write(record + "\n")

    def copy(self):
        return deepcopy(self)


def node_from_g2o_vertex(g2o_line, is_3d):
    entries = g2o_line.split()
    dimensions = {
        "VERTEX_SE2": 5,
        "VERTEX_XY": 4,
        "VERTEX_SE3:QUAT": 9,
        "VERTEX_TRACKXYZ": 5,
    }
    if not entries or len(entries) != dimensions.get(entries[0]):
        raise ValueError("Invalid G2O vertex record")

    if not is_3d:
        if g2o_line.startswith("VERTEX_SE2"):
            node_type = NodeType.POSE
        elif g2o_line.startswith("VERTEX_XY"):
            node_type = NodeType.LANDMARK
        else:
            raise ValueError("Unhandled input node type {}".format(g2o_line.split()[0]))

        key = int(g2o_line.split()[1])
        pose = Pose2D(g2o_line)
        return Node(key, node_type, pose)
    else:
        if g2o_line.startswith("VERTEX_SE3:QUAT"):
            node_type = NodeType.POSE
        elif g2o_line.startswith("VERTEX_TRACKXYZ"):
            node_type = NodeType.LANDMARK
        else:
            raise ValueError("Unhandled input node type {}".format(g2o_line.split()[0]))

        key = int(g2o_line.split()[1])
        pose = Pose3D(g2o_line)
        return Node(key, node_type, pose)


def edge_from_g2o_edge(g2o_line, is_3d):
    entries = g2o_line.split()
    dimensions = {
        "EDGE_SE2": 12,
        "EDGE_SE2_XY": 8,
        "EDGE_SE3:QUAT": 31,
        "EDGE_SE3_TRACKXYZ": 12,
    }
    if not entries or len(entries) != dimensions.get(entries[0]):
        raise ValueError("Invalid G2O edge record")

    if not is_3d:
        kf = int(g2o_line.split()[1])
        kt = int(g2o_line.split()[2])
        if g2o_line.split()[0] == "EDGE_SE2":
            if kt == kf + 1:
                edge_type = EdgeType.ODOM
            else:
                edge_type = EdgeType.LOOP_CLOSURE

            covar = [float(c) for c in g2o_line.split()[6:12]]
        elif g2o_line.split()[0] == "EDGE_SE2_XY":
            edge_type = EdgeType.LANDMARK
            covar = [float(c) for c in g2o_line.split()[5:8]]
        else:
            raise ValueError("Unhandled input edge type {}".format(g2o_line.split()[0]))

        pose = Pose2D(g2o_line)
        return Edge(kf, kt, edge_type, pose, covar)
    else:
        kf = int(g2o_line.split()[1])
        kt = int(g2o_line.split()[2])
        if g2o_line.split()[0] == "EDGE_SE3:QUAT":
            if kt == kf + 1:
                edge_type = EdgeType.ODOM
            else:
                edge_type = EdgeType.LOOP_CLOSURE

            covar = [float(c) for c in g2o_line.split()[10:31]]
        elif g2o_line.split()[0] == "EDGE_SE3_TRACKXYZ":
            edge_type = EdgeType.LANDMARK
            covar = [float(c) for c in g2o_line.split()[6:12]]
        else:
            raise ValueError("Unhandled input edge type {}".format(g2o_line.split()[0]))

        pose = Pose3D(g2o_line)
        return Edge(kf, kt, edge_type, pose, covar)


def read_pose_graph_from_g2o(filename, is_3d):
    graph = Graph()
    with open(filename) as source:
        for line_number, line in enumerate(source, start=1):
            line = line.strip()
            if not line or line.startswith("#"):
                continue

            try:
                if line.startswith("VERTEX"):
                    node = node_from_g2o_vertex(line, is_3d)
                    if node.key in graph.nodes:
                        raise ValueError(f"Duplicate vertex {node.key}")

                    graph.add_node(node)
                elif line.startswith("EDGE"):
                    graph.add_edge(edge_from_g2o_edge(line, is_3d))
                else:
                    raise ValueError(f"Unsupported G2O record {line.split()[0]}")
            except (ValueError, IndexError) as error:
                raise ValueError(f"{filename}:{line_number}: {error}") from error

    for edge in graph.edges:
        if edge.key_from not in graph.nodes or edge.key_to not in graph.nodes:
            raise ValueError("G2O edge references a missing vertex")

    return graph


def edge_weights(graph, log):
    """Return final weights aligned with serialized edges, excluding priors."""
    weights = log.get("edge_weights")
    if weights is None:
        raise ValueError("Log has no final edge_weights; rerun the optimization")

    if len(weights) != len(graph.edges) or any(
        not math.isfinite(weight) for weight in weights
    ):
        raise ValueError("Final weights must be finite and match the graph edges")

    return weights
