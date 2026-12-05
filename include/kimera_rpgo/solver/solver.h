#pragma once
#include <set>
#include <vector>

#include "kimera_rpgo/solver/solver_config.h"
#include "kimera_rpgo/solver/solver_types.h"

namespace gtsam {
class NonlinearFactorGraph;
class Values;
}  // namespace gtsam

namespace kimera_rpgo {

class Solver {
 public:
  using IterationCallback = kimera_rpgo::IterationCallback;

  Solver(const SolverConfig& config);
  virtual ~Solver();

  gtsam::Values solve(const gtsam::NonlinearFactorGraph& factors,
                      const gtsam::Values& initial,
                      std::vector<double>& weights);

  void clear();

  const SolverLog& getLog() const { return log_; }

  void setKnownInliers(const std::set<size_t>& indices) { known_inliers_ = indices; }

  void setCorruptedOdom(const std::set<size_t>& indices) {
    corrupted_odom_indices_ = indices;
  }

  void setIterationCallback(const IterationCallback& callback) {
    iter_callback_ = callback;
  }

 protected:
  virtual gtsam::Values optimize(const gtsam::NonlinearFactorGraph& factors,
                                 const gtsam::Values& initial,
                                 std::vector<double>& weights) = 0;

  SolverLog log_;
  SolverConfig config_;
  std::set<size_t> known_inliers_;
  std::set<size_t> corrupted_odom_indices_;
  IterationCallback iter_callback_;
};

}  // namespace kimera_rpgo
