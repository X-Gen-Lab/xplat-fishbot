/**
 * \file            main.c
 * \brief           Transfer ESP-IDF startup to the product owner.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "app.h"

/** \brief           Enter only once per cold boot. */
void app_main(void) {
    fb_app_run();
}
