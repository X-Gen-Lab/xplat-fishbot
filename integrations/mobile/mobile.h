/**
 * \file            mobile.h
 * \brief           Serialized mobile service on the communication owner.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_MOBILE_H
#define FISHBOT_MOBILE_H
#include "app.h"
#include <stddef.h>

enum { FB_CLIENTS = 4, FB_INPUT = 512, FB_OUTPUT = 2048 };

typedef enum {
    FB_SOURCE_NONE,
    FB_SOURCE_MOBILE_WIFI,
    FB_SOURCE_MOBILE_BLE,
    FB_SOURCE_ROS_TELEOP,
    FB_SOURCE_ROS_NAVIGATION,
    FB_SOURCE_SERVICE
} fb_source_t;

typedef struct {
    const char *name, *mode, *network, *key;
    bool motion, mecanum, local, navigation, simulated;
    uint32_t config_version;
    uint32_t (*random)(void);
    bool (*pair_once)(const char* input);
    bool (*configure)(bool ap, const char* ssid, const char* password,
                      uint32_t version);
    bool (*navigate)(bool cancel, double x, double y, double yaw,
                     uint64_t issued);
    bool (*navigating)(void);
    /* Local radio admission is distinct from external ROS delivery. */
    bool (*radio_submit)(const fb_mailbox_t* message);
    bool (*submit)(const fb_mailbox_t* message);
    unsigned heap, largest, stack;
} fb_mobile_options_t;

/**
 * \brief           Bind options for the lifetime of one communication owner.
 * \param[in]       options: Stable storage, random must supply entropy.
 */
void fb_mobile_init(const fb_mobile_options_t* options);

/**
 * \brief           Drop a connection and revoke its lease if held.
 * \param[in]       slot: Reusable transport index from zero to FB_CLIENTS-1.
 */
void fb_mobile_close(unsigned slot);

/**
 * \brief           Dispatch one nonterminated text frame, serialized by port.
 * \param[in]       slot: Transport index.
 * \param[in]       input: Borrowed bytes, never retained.
 * \param[in]       len: Input byte count, at most FB_INPUT.
 * \param[in]       now: Monotonic service time in microseconds.
 * \param[out]      out: FB_OUTPUT bytes. Never send on zero return.
 * \return          Encoded response bytes or zero to close.
 */
size_t fb_mobile_frame(unsigned slot, const char* input, size_t len,
                       uint64_t now, char* out);

/**
 * \brief           Poll lease and latest state on the same serialized owner.
 * \param[in]       slot: Transport index, including when unauthenticated.
 * \param[in]       now: Monotonic microseconds.
 * \param[out]      out: FB_OUTPUT bytes, one JSON object on success.
 * \return          Bytes ready, zero if no handshake or nothing to send.
 */
size_t fb_mobile_poll(unsigned slot, uint64_t now, char* out);

#endif
