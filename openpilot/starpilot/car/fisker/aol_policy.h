#pragma once

#include "openpilot/selfdrive/pandad/aol_protocol.h"

// The car port always sets FiskerSafetyFlags.SECOC; the panda rejects any other param.
inline bool fisker_aol_param(uint16_t param) {
  return param == 2U;
}

inline constexpr AolSafetyProfile FISKER_AOL_PROFILE{41U, fisker_aol_param, true};
