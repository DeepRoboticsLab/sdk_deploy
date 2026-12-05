#include "motion_state_access.h"
#include "motion_state_feedback.hpp"
uint8_t CurrentMotionState(MotionStateFeedback *feedback) {
  return feedback->GetCurrentState();
}
