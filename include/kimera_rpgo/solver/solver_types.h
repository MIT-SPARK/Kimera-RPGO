#pragma once

#include <chrono>
#include <cstddef>
#include <functional>

namespace kimera_rpgo {
using IterationCallback = std::function<void(size_t, double, double)>;

struct SolverLog {
  size_t num_variables = 0;
  size_t num_factors = 0;
  std::chrono::milliseconds elapsed{0};
  void print() const;
};

}  // namespace kimera_rpgo
