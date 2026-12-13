/**
 * \file            host.h
 * \brief           Process lifetime of the Linux transport adapter.
 * \author          FishBot maintainers
 */
#ifndef FISHBOT_HOST_H
#define FISHBOT_HOST_H

/**
 * \brief           Create one isolated process-scoped robot.
 * \param[in]       flags: Bits 0 observe, 1 differential, 2 ROS, 3 LAN,
 *                  4 physical read-only ROS observer.
 * \param[in]       key: Optional pairing key, borrowed until shutdown.
 * \param[in]       seed: Sensor noise seed.
 * \param[in]       load: Fractional load within the SIL envelope.
 * \param[in]       jitter: Sample jitter in microseconds.
 * \param[in]       fault: Local test fault selected before startup.
 * \return          Zero only when service initialization succeeded.
 */
int fb_host_start(unsigned flags, const char* key, unsigned seed, double load,
                  unsigned jitter, unsigned fault);

/** \brief           Revoke all owners before process teardown. */
void fb_host_stop(void);

#endif
