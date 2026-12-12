/**
 * \file            board.h
 * \brief           Start sensor acquisition and copy its latest sample.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_BOARD_H
#define FISHBOT_BOARD_H
#include "fishbot/panel.h"
#include "xp_idf_io.h"

/**
 * \brief           Allocate queues once in the startup task.
 * \return          False leaves startup responsible for releasing queues.
 */
bool fb_sensors_prepare(void);

/**
 * \brief           Release unused queues before ownership transfer.
 */
void fb_sensors_release_queues(void);

/**
 * \brief           Transfer queues and boot-lifetime devices to CPU0.
 * \param[in]       imu: Shared I2C binding or NULL when unavailable.
 * \param[in]       led: LED binding or NULL when unavailable.
 * \param[in]       read: Synchronous snapshot callback, retained for life.
 * \return          False leaves queues and devices with startup.
 */
bool fb_sensors_start(const xp_idf_i2c* imu, const xp_idf_gpio* led,
                      fb_panel_read_t read);

/**
 * \brief           Read a copy of the latest measurements without waiting.
 * \param[out]      out: Caller storage. Check status and timestamp.
 */
void fb_sensors_get(fb_readings_t* out);
#endif
