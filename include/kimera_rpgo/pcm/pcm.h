#pragma once

#include <cstddef>
#include <memory>
#include <set>
#include <vector>

#include "kimera_rpgo/pcm/pcm_config.h"

namespace gtsam {
class NonlinearFactorGraph;
}

namespace kimera_rpgo {

namespace detail {
class Pcm;
}  // namespace detail

class Pcm {
 public:
  Pcm(const PcmConfig& config);
  ~Pcm();

  void processBatch(const gtsam::NonlinearFactorGraph& factors,
                    const std::set<size_t>& corrupted_odom_indices = {});
  void processIncremental(const gtsam::NonlinearFactorGraph& new_factors);

  const gtsam::NonlinearFactorGraph& getInlierGraph() const;
  const std::vector<size_t>& getInlierIndices() const;

 private:
  std::unique_ptr<detail::Pcm> impl_;
};

}  // namespace kimera_rpgo
