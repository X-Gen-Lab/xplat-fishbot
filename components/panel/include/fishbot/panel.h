/**
 * \file            panel.h
 * \brief           Read-only presentation and bounded display transactions.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_PANEL_H
#define FISHBOT_PANEL_H

#include "fishbot/control.h"
#include "fishbot/sensing.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { FB_PANEL_ADDR = 0x3c, FB_PANEL_W = 128, FB_PANEL_PAGES = 8 };
typedef enum {
    FB_LINK_LOCAL,
    FB_LINK_WAIT_NET,
    FB_LINK_WAIT_AGENT,
    FB_LINK_CONNECTING,
    FB_LINK_CONNECTED,
    FB_LINK_UNSYNCED,
    FB_LINK_DISCONNECTED,
    FB_LINK_RECONNECTING
} fb_link_state_t;

typedef struct {
    fb_link_state_t state;
    bool network, agent, session, synced;
    uint64_t at_us, message_us, published_us;
} fb_link_t;

typedef enum {
    FB_STARTING,
    FB_DRIVE_READY,
    FB_WORKER_READY,
    FB_READY,
    FB_DRIVE_FAILED,
    FB_WORKER_FAILED,
    FB_TIMER_FAILED
} fb_boot_t;

/** \brief           Local OLED copy. Never serialize the one-use code. */
typedef struct {
    char name[21], address[16];
    bool available, ap, secure;
    uint32_t pin;
} fb_web_info_t;

typedef struct {
    fb_boot_t boot;
    fb_web_info_t web;
    fb_link_t link;
    fb_readings_t sensors;
    fb_drive_state_t state;
    fb_drive_reason_t reason;
    uint64_t sample_us;
    uint32_t cycle, worst_us, missed;
    unsigned fault_write_mask;
    uint32_t off_failures, timing_faults;
    bool off_failed, timing_failed;
    bool commissioned, disabled, odom_valid, permitted;
    unsigned valid, failed_wheel, write_mask;
    fb_planar_t pose, twist;
    double measured[4];
} fb_panel_input_t;

typedef void (*fb_panel_read_t)(fb_panel_input_t* out);

typedef enum {
    FB_PAGE_BOOT,
    FB_PAGE_DASH,
    FB_PAGE_WHEELS,
    FB_PAGE_SENSORS,
    FB_PAGE_ODOM,
    FB_PAGE_LINK,
    FB_PAGE_FAULT,
    FB_PAGE_SYSTEM,
    FB_PAGE_COUNT
} fb_page_t;

/* Short-lived projection. The renderer never retains the input address. */
typedef struct {
    const fb_panel_input_t* input;
    uint64_t now;
    bool fresh, odom, link_stale, tx_stale;
    uint8_t imu, sonar;
} fb_view_t;
typedef uint8_t fb_frame_t[FB_PANEL_PAGES][FB_PANEL_W];
typedef bool (*fb_panel_tx_t)(const uint8_t* bytes, unsigned size);
typedef struct {
    fb_frame_t image, sent;
    uint8_t known[FB_PANEL_PAGES];
    unsigned page, col, frames, transfers;
    bool active, started, busy, positioned;
    uint64_t sampled, changed;
    uint32_t priority;
    fb_page_t target;
} fb_panel_t;

/**
 * \brief           Derive freshness from monotonic microseconds, without I/O.
 * \param[in]       input: Immutable, live until drawing completes.
 * \param[in]       now: Monotonic microseconds including any queue age.
 * \return          View with separate control, link and sensor validity.
 */
fb_view_t fb_panel_view(const fb_panel_input_t* input, uint64_t now);

/**
 * \brief           Paint an entire 128 by 64 monochrome image synchronously.
 * \param[out]      frame: Eight writable rows of 128 vertical byte columns.
 * \param[in]       view: Borrowed projection with live input.
 * \param[in]       page: One of the eight defined layouts.
 * \note            No bus access. The runtime selects pages through update.
 */
void fb_panel_draw(fb_frame_t frame, const fb_view_t* view, fb_page_t page);

/**
 * \brief           Start blank after address probe, before the first frame.
 * \param[out]      p: Exclusive display storage owned by the sensing task.
 * \param[in]       tx: One synchronous transaction, no retained buffer.
 * \return          False leaves writes disabled until a fresh initialization.
 */
bool fb_panel_begin(fb_panel_t* p, fb_panel_tx_t tx);

/**
 * \brief           Select and draw a page. Never performs a bus transaction.
 * \param[in,out]   p: Sensing task display storage.
 * \param[in]       input: Value snapshot, borrowed for this call only.
 * \param[in]       now: Monotonic microseconds.
 * \return          True on redraw, including urgent in-flight replacement.
 */
bool fb_panel_update(fb_panel_t* p, const fb_panel_input_t* input,
                     uint64_t now);

/**
 * \brief           Send at most one command or 16 image bytes synchronously.
 * \param[in,out]   p: Same exclusive state used for update.
 * \param[in]       tx: Consumes its borrowed buffer before returning.
 * \return          False permanently inhibits writes on this display session.
 */
bool fb_panel_step(fb_panel_t* p, fb_panel_tx_t tx);

#ifdef __cplusplus
}
#endif
#endif
