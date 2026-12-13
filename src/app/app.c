/**
 * \file            app.c
 * \brief           Own the cold boot and unwind unclaimed devices.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "app.h"
#include "control_loop.h"
#include "esp_log.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "xp_devices.h"

#ifdef FISHBOT_MOBILE
/** \brief           Merge independent control and network value copies. */
static void read_panel(fb_panel_input_t* out) {
    fb_control_read_panel(out);
    fb_mobile_panel(out);
}
#endif

/** \brief           Keep display diagnostics available on a drive failure. */
static void start_sensors(void) {
#ifdef FISHBOT_MOBILE
    fb_panel_read_t panel = read_panel;
#else
    fb_panel_read_t panel = fb_control_read_panel;
#endif
    bool i2c = xp_idf_i2c_init(&xp_device_imu_bus);
    bool led = xp_idf_gpio_init(&xp_device_status_led);
    if (fb_sensors_prepare() &&
        fb_sensors_start(i2c ? &xp_device_imu_bus : NULL,
                         led ? &xp_device_status_led : NULL, panel)) {
        return;
    }
    fb_sensors_release_queues();
    esp_err_t released = xp_idf_io_release_all();
    ESP_LOGE("fishbot", "sensors unavailable, cleanup=%d", released);
}

void fb_app_run(void) {
    /* app_main is the only startup context. Hot restart is not supported. */
    static bool s_entered;
    if (s_entered) {
        return;
    }
    s_entered = true;
#if defined(FISHBOT_MOBILE) && !defined(FISHBOT_ROS)
    bool drive = fb_drive_open_mobile();
#else
    bool drive = fb_drive_open();
#endif
    fb_control_boot(drive ? FB_DRIVE_READY : FB_DRIVE_FAILED);
    if (!drive) {
        bool closed = fb_drive_close();
        ESP_LOGE("fishbot", "drive init failed, cleanup=%d", closed);
    }
    /* A live sensor task keeps its queues and bus even in diagnostic mode. */
    start_sensors();
    if (!drive) {
        return;
    }
    if (!fb_control_create()) {
        fb_control_boot(FB_WORKER_FAILED);
        bool closed = fb_drive_close();
        ESP_LOGE("fishbot", "worker failed, cleanup=%d", closed);
        return;
    }
    fb_control_boot(FB_WORKER_READY);
#ifdef FISHBOT_MOBILE
    fb_mobile_start();
#elif defined(FISHBOT_ROS)
    /* Finish flash access for network settings before the first release. */
    fb_ros_start();
#endif
    fb_control_release();
    for (;;) {
        fb_control_report();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
