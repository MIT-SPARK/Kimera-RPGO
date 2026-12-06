import kimera_rpgo as rpgo
import pytest
from kimera_rpgo.config_utils import cost_from_str


def test_cost_labels_accept_the_reported_truncated_loss_name():
    assert cost_from_str("Truncated-Quadratic-Loss") == rpgo.LossType.TLS


def test_unknown_cost_labels_are_reported():
    with pytest.raises(ValueError, match="Unknown robust cost"):
        cost_from_str("unknown")
