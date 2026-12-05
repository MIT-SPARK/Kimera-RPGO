#pragma once

#include <chrono>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "kimera_rpgo/rpgo_config.h"
#include "kimera_rpgo/solver/solver_types.h"

namespace gtsam {
class NonlinearFactorGraph;
class Values;
}  // namespace gtsam

namespace kimera_rpgo {

struct RpgoLog {
  size_t num_variables = 0;
  size_t num_factors = 0;

  std::chrono::milliseconds elapsed{0};
};

class Rpgo {
 public:
  Rpgo(const RpgoConfig& config, bool print_config = true);
  ~Rpgo();

  void clear();

  //! Replace the input and clear results and graph-specific factor indices.
  void loadG2o(const std::string& g2o, bool is_3d);

  void addFactors(const gtsam::NonlinearFactorGraph& factors);

  void addValues(const gtsam::Values& values);

  void fixFirstPose(bool is_3d);

  void setKnownInliers(std::set<size_t> indices);

  void setCorruptedOdom(size_t index);

  void run();

  //! Save a result; nonempty input requires a successful run.
  void writeResult(const std::string& output_g2o) const;

  //! Save run statistics and weights in serialized G2O edge order.
  void writeLog(const std::string& output_json) const;

  //! Results are cleared when input changes or a run fails.
  const gtsam::Values& getResult() const;
  const gtsam::NonlinearFactorGraph& getFactors() const;
  const std::vector<double>& getInlierWeights() const;
  const SolverLog& getSolverLog() const;
  const RpgoLog& getLog() const;
  void setIterationCallback(const IterationCallback& callback);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace kimera_rpgo
