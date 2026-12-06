#pragma once

#include <memory>

namespace kimera_rpgo {

struct Pose {
  using Ptr = std::unique_ptr<Pose>;
  virtual ~Pose() = default;
  virtual Pose::Ptr compose(const Pose::Ptr& other) const = 0;

  virtual Pose::Ptr inverse() const = 0;

  virtual Pose::Ptr between(const Pose::Ptr& other) const = 0;
};

}  // namespace kimera_rpgo
