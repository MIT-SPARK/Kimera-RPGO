from kimera_rpgo.experiments.utils import DataConfig, ExpConfig, make_rpgo_config


def test_dataset_overrides_do_not_leak():
    experiment = ExpConfig("gnc", "GNC", use_gnc=True)
    first = DataConfig("first", "First", "first.g2o", outlier_threshold=2)
    second = DataConfig("second", "Second", "second.g2o")
    configured = make_rpgo_config(experiment, first)
    reused = make_rpgo_config(experiment, second)
    assert configured.solver_config.gnc_params.barc_sq == 4
    assert reused.solver_config.gnc_params.barc_sq == 0
    assert reused.loss_threshold_c == 0
