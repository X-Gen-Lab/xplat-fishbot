/**
 * \file            codec.h
 * \brief           Fixed-size mobile v1 command decoder.
 * \author          FishBot maintainers
 */
#ifndef FISHBOT_CODEC_H
#define FISHBOT_CODEC_H
#include "mobile.h"

typedef enum {
    FB_HELLO,
    FB_INFO,
    FB_AUTH,
    FB_SYNC,
    FB_CLAIM,
    FB_ARM,
    FB_DRIVE,
    FB_RELEASE,
    FB_SOFT_STOP,
    FB_CONFIG,
    FB_GOAL,
    FB_CANCEL
} fb_operation_t;

typedef struct {
    fb_operation_t op;
    uint32_t id, seq, version;
    unsigned duty_pct, idle_s;
    fb_pid_t pid;
    uint64_t session, lease, epoch, ticket;
    fb_planar_t velocity;
    const char *type, *key, *mode, *ssid, *password;
    char text[FB_INPUT + 1];
} fb_command_t;

/**
 * \brief           Decode a flat ASCII command in communication context.
 * \param[in]       bytes: Borrowed frame. Embedded NUL is invalid.
 * \param[in]       size: Frame length in bytes.
 * \param[out]      cmd: Owns all strings until overwritten. Ignore on error.
 * \return          Static error code, or null on a complete valid command.
 */
const char* fb_decode(const char* bytes, size_t size, fb_command_t* cmd);

#endif
