"""Conversions shared by Python examples and experiments."""

from kimera_rpgo._kimera_rpgo_bindings import LossType


def cost_from_str(cost_str):
    name = cost_str.lower()
    if name.startswith("truncate"):
        return LossType.TLS

    costs = {
        "none": LossType.LS,
        "ls": LossType.LS,
        "quadratic": LossType.LS,
        "huber": LossType.HUBER,
        "gm": LossType.GM,
        "tukey": LossType.TUKEY,
        "tls": LossType.TLS,
    }
    try:
        return costs[name]
    except KeyError as error:
        raise ValueError(f"Unknown robust cost: {cost_str}") from error
