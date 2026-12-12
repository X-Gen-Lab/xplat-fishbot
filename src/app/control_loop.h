/**
 * \file            control_loop.h
 * \brief           Control task startup and read-only telemetry.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_CONTROL_LOOP_H
#define FISHBOT_CONTROL_LOOP_H

#include "fishbot/panel.h"

/**
 * \brief           Create a parked control owner after the drive is open.
 * \return          False before ownership transfer on configuration or task
 *                  creation failure. The startup task then closes the drive.
 */
bool fb_control_create(void);

/** \brief           Release the newly created owner once startup is complete.
 */
void fb_control_release(void);

/**
 * \brief           Update startup progress before releasing the worker.
 * \param[in]       boot: Actual stage or unrecoverable startup error.
 */
void fb_control_boot(fb_boot_t boot);

/**
 * \brief           Copy one display view without waiting for the next cycle.
 * \param[out]      out: Sensor-owned destination. Sensor fields stay intact.
 */
void fb_control_read_panel(fb_panel_input_t* out);

/** \brief           Print statistics from the low-priority startup task. */
void fb_control_report(void);

#endif
