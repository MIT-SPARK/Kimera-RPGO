#pragma once

#include <iosfwd>

#include "kimera_rpgo/pcm/pcm_config.h"
#include "kimera_rpgo/solver/solver_config.h"

namespace kimera_rpgo {

struct RpgoConfig {
  enum class SolverType {
    LEAST_SQUARES,
    GRADIENT
  } solver_type = SolverType::LEAST_SQUARES;

  bool use_pcm = false;

  SolverConfig solver_config;
  PcmConfig pcm_config;

  LossType loss_type = LossType::LS;
  double loss_threshold_c = 0.0;  // For loss_type

  bool print_summary = true;
};

std::ostream& operator<<(std::ostream& os, const RpgoConfig::SolverType& type);

std::ostream& operator<<(std::ostream& os, const RpgoConfig& config);

}  // namespace kimera_rpgo
