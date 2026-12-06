# Kimera-RPGO
Small Python bound library for outlier robust pose-graph optimization (RPGO).

## Dependencies
The C++ library requires CMake 3.18+, a C++17 compiler, GTSAM, and nlohmann-json.
Python bindings require Python 3.12+ and pybind11.

## Install (C++)
```
git clone git@github.com:MIT-SPARK/Kimera-RPGO.git kimera_rpgo
cd kimera_rpgo
mkdir build && cd build
cmake .. && make -j4
```

CMake builds disable Python bindings and interprocedural optimization by default.
Enable them with `-DKIMERA_RPGO_BUILD_PYTHON_BINDINGS=ON` and `-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON`, respectively.

## Install (Python)
```
git clone git@github.com:MIT-SPARK/Kimera-RPGO.git kimera_rpgo
cd kimera_rpgo
pip install -e .
```

GTSAM must be available when building and running the Python bindings.
To load and display point clouds, install Open3D with `pip install '.[pointcloud]'`.

## Experiment
After installing the Python package, run experiment tools as modules.
A simple example is available as `kimera_rpgo.experiments.simple_example`.
For example, using a nonlinear least squares solver simply do
```bash
python -m kimera_rpgo.experiments.simple_example <input-g2o> <output-g2o> -nls
```
To run with a Huber loss
```bash
python -m kimera_rpgo.experiments.simple_example <input-g2o> <output-g2o> -nls -r huber
```
Gradient descent is also supported
```bash
python -m kimera_rpgo.experiments.simple_example <input-g2o> <output-g2o> -gd
```
To run with GNC (Graduated Non-Convexity) with some inlier probability (0.7)
```bash
python -m kimera_rpgo.experiments.simple_example <input-g2o> <output-g2o> -nls -g 0.7
```

Run a configured comparison with `python -m kimera_rpgo.experiments.comparison_experiment <config-yaml>`.
Comparison metrics require synthetic outliers to follow the reference edges in the input graph.

## Solver configuration

To configure RPGO, fill out the section(s) of the `SolverConfig` struct corresponding to your choice of solver:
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

Select GN, LM, or Dogleg with `solver_config.least_squares_option` and configure `gauss_newton`, `levenberg_marquardt`, or `dogleg`, respectively.
For conjugate gradient, set `RpgoConfig::solver_type` to `RpgoConfig::SolverType::GRADIENT` and configure `solver_config.gradient`.

> :warning:**Warning**<br>
> GNC only supports second-order solvers (primarily Gauss-Newton and Levenberg-Marquardt) and only TLS or GM losses.

> :warning:**Warning**<br>
> The only first-order solver that is supported currently is `GradientOption::CONJUGATE`.
