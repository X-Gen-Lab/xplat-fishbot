/**
 * \file            profile.h
 * \brief           Socket calibration estimates for observation only.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_PROFILE_H
#define FISHBOT_PROFILE_H

#include "mapping.h"

/* Identity here means connector order only. Wheel positions are unverified. */
static const fb_wheel_map_t s_board_mapping = {.socket_of_wheel = {0, 1, 2, 3},
                                               .verified = false};

/* Neither a network message nor stored settings can commission this build. */
static const fb_calibration_t s_board_profile = {
    .g = {FB_DIFFERENTIAL,
          .360,
          .216,
          .18,
          {.000103133, .000103133, .000103133, .000103133}},
    .motor_sign = {-1, 1, -1, 1},
    .encoder_sign = {1, -1, 1, -1},
    .kp = .6,
    .ki = 1.5,
    .max_duty = .15,
    .max_feedback_mps = 1.5,
    .channel_mask = 1,
    .commissioned = false};

#endif
