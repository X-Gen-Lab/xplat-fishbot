/**
 * \file            drive.h
 * \brief           Own PCNT and MCPWM for four motor connectors.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_DRIVE_H
#define FISHBOT_DRIVE_H
#include "fishbot/control.h"

/**
 * \brief           Allocate counters and PWM channels before control starts.
 * \return          False on duplicate open or initialization failure.
 */
bool fb_drive_open(void);

/**
 * \brief           Use the standalone mobile carrier of 1 kHz.
 * \return          False on duplicate open or initialization failure.
 */
bool fb_drive_open_mobile(void);

/**
 * \brief           Unwind unclaimed hardware in reverse acquisition order.
 * \return          False keeps failed handles owned and blocks reopening.
 */
bool fb_drive_close(void);

/**
 * \brief           Sample all counters from the single control owner.
 * \param[in,out]   s: Borrowed sample. Sets valid bits and times in us.
 */
void fb_drive_sample(fb_feedback_t* s);

/**
 * \brief           Commit one signed duty on the control worker.
 * \param[in]       ctx: Unused callback context, NULL is valid.
 * \param[in]       wheel: Zero-based connector index.
 * \param[in]       duty: Finite fraction in the range [-1,1].
 * \return          False requires immediate off across every connector.
 */
bool fb_drive_write(void* ctx, unsigned wheel, double duty);

/**
 * \brief           Attempt both force-low operations on every connector.
 * \param[in]       ctx: Unused callback context, NULL is valid.
 * \return          True means SDK success only. Motion is unconfirmed.
 */
bool fb_drive_off(void* ctx);
#endif
