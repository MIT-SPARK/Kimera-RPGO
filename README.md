# Kimera-RPGO
Small Python bound library for outlier robust pose-graph optimization (RPGO).

## Dependencies
This project depends on GTSAM.

## Install (C++)
```
git clone git@github.com:MIT-SPARK/Kimera-RPGO.git kimera_rpgo
cd kimera_rpgo
mkdir build && cd build
cmake .. && make -j4
```

## Install (Python)
```
git clone git@github.com:MIT-SPARK/Kimera-RPGO.git kimera_rpgo
cd kimera_rpgo
pip install -e .
```

## Solver configuration

Configuration uses data-only value structs with no GTSAM optimizer dependencies.
Each solver owns a snapshot; later changes to the original configuration do not
affect it. Gauss–Newton, LM, Dogleg, and conjugate gradient have separate settings:

```cpp
#include <kimera_rpgo/rpgo.h>

kimera_rpgo::RpgoConfig config;
config.solver_config.least_squares_option = kimera_rpgo::LeastSquaresOption::LM;
config.solver_config.levenberg_marquardt.optimizer.max_iterations = 200;
config.solver_config.levenberg_marquardt.lambda_initial = 1e-4;
config.solver_config.use_gnc = true;
config.solver_config.gnc_params.inlier_probability = 0.7;
kimera_rpgo::Rpgo optimizer(config);
```

Select GN, LM, or Dogleg with `solver_config.least_squares_option` and configure
`gauss_newton`, `levenberg_marquardt`, or `dogleg`, respectively. For conjugate
gradient, set `RpgoConfig::solver_type` to `RpgoConfig::SolverType::GRADIENT` and
configure `solver_config.gradient`.

Namespace-level `LeastSquaresOption` and `GradientOption` aliases provide
shorter enum names; the original nested names remain available.

GNC supports GN and LM with TLS or GM losses; it cannot be combined with the
gradient solver. `GradientOption::GRADIENT` is unsupported; use the default
`GradientOption::CONJUGATE`.

This replaces `optimizer_params`, GTSAM parameter aliases, and the
`set*Params*` methods. Assign values directly in C++ and Python. GNC is enabled
by `solver_config.use_gnc`, independently of its settings. Rebuild downstream
libraries after updating; configuration layouts have changed.

`rpgo_config.h`, `solver/solver_config.h`, and `pcm/pcm_config.h` provide
configuration declarations without GTSAM implementation headers. Include GTSAM
graph and geometry definitions explicitly where they are used. RPGO stores its
operational state behind a private implementation; rebuild downstream libraries
after updating.

## Experiment
Simple example is given in `experiments/simple_example.py`
For example, using a nonlinear least squres solver simply do
```bash
python experiments/simple_example.py <input-g2o> <output-g2o> -nls
```
To run with a Huber loss
```bash
python experiments/simple_example.py <input-g2o> <output-g2o> -nls -r huber
```
Gradient descent is also supported
```bash
python experiments/simple_example.py <input-g2o> <output-g2o> -gd
```
To run with GNC (Graduated Non-Convexity) with some inlier probability (0.7)
```bash
python experiments/simple_example.py <input-g2o> <output-g2o> -nls -g 0.7
```