/**
 * \file            profile_probe.c
 * \brief           Report the effective board constants to the host check.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 *
 * \details         Compile the product headers so that expressions are
 *                  evaluated by the same C compiler as the host tests.
 */

#include "board_pins.h"
#include "profile.h"
#include <stdio.h>

/** \brief           Print configuration and four rows in connector order. */
int main(void) {
    printf("%d %u %d %d %d %d %d %d %d %d\n", (int)s_board_profile.commissioned,
           s_board_profile.channel_mask, TRIG_PIN, ECHO_PIN, SUPPLY_PIN,
           (int)s_board_mapping.verified, s_board_mapping.socket_of_wheel[0],
           s_board_mapping.socket_of_wheel[1],
           s_board_mapping.socket_of_wheel[2],
           s_board_mapping.socket_of_wheel[3]);
    for (unsigned i = 0; i < 4; ++i) {
        printf("%d %d %d %d %d %d\n", motor_pins[i][0], motor_pins[i][1],
               motor_pins[i][2], motor_pins[i][3],
               s_board_profile.motor_sign[i], s_board_profile.encoder_sign[i]);
    }
    return 0;
}
