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

### Saving results

After `run()` succeeds, use `writeResult()` to save the optimized graph and `writeLog()` to save its summary and `edge_weights`.
Weights follow the order of edges in the saved G2O file; priors and unsupported factors are omitted, and PCM-rejected edges have zero weight.
Changing the input or a failed run clears the previous result; `edge_weights` is null until another run succeeds, and saving a nonempty graph requires a result for that input.
Saving an empty graph and log is supported before input arrives, with `edge_weights` set to an empty array.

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
