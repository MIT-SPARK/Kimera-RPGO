#pragma once
#include <cstddef>
#include <string>
#include <vector>
namespace gtsam {
class NonlinearFactorGraph;
class Values;
}  // namespace gtsam

namespace kimera_rpgo {

template <typename T, typename Ptr>
T* factor_pointer_cast(Ptr& ptr) {
  return dynamic_cast<T*>(ptr.get());
}

template <typename T, typename Ptr>
bool factor_is_underlying_type(Ptr& ptr) {
  return dynamic_cast<T*>(ptr.get()) != nullptr;
}

//! Factor indices in serialized G2O edge order; priors are omitted.
std::vector<size_t> g2oEdgeIndices(const gtsam::NonlinearFactorGraph& graph);

void saveG2o(const gtsam::NonlinearFactorGraph& graph,
             const gtsam::Values& estimate,
             const std::string& filename);
}  // namespace kimera_rpgo
