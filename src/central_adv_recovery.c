// SPDX-License-Identifier: GPL-2.0-or-later
//
// Right/central advertising recovery for torabo-tsuki LP.
//
// Symptom this addresses (2026-12-24): both halves still work over USB and
// the split link is alive, but the host BLE link is down on both PCs and
// advertising does not restart until a power cycle or a USB plug event.
// ZMK's update_advertising() has no "desired CONN, current CONN" case, so
// if the advertising_status stays CONN while the actual advertising has
// stopped, nothing restarts it. This file periodically checks whether the
// active profile has been disconnected for a while and, if so, tries to
// start the same connectable advertising ZMK itself uses. If advertising
// is already running, bt_le_adv_start() returns -EALREADY and nothing
// happens. A successful restart is evidence that advertising really had
// stopped, so it is recorded in settings and announced with an LED mark
// (5 fast blinks x 2 sets) once the host reconnects, so the recovery does
// not pass unnoticed. The trigger of the disconnect itself stays unknown.
//
// Inclusion is decided by CMakeLists.txt (right shield, central role only),
// so no Kconfig wiring is needed. No conf changes are required.

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#if IS_ENABLED(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif

#include <zmk/activity.h>
#include <zmk/ble.h>
#include <zmk/usb.h>

LOG_MODULE_REGISTER(central_adv_recovery, CONFIG_ZMK_LOG_LEVEL);

#define MONITOR_INITIAL_DELAY_MS 5000
#define MONITOR_INTERVAL_MS 3000
#define UNCONNECTED_THRESHOLD_MS 10000
#define RECONNECT_WAIT_MS 60000
#define SAVE_MIN_INTERVAL_MS (10 * 60 * 1000)

#define LED_BLINK_ON_MS 70
#define LED_BLINK_OFF_MS 70
#define LED_SET_GAP_MS 600
#define LED_MARK_DELAY_MS 3000 /* after reconnect: 1s connected light + 2s */
#define LED_BOOT_LONG_ON_MS 500
#define LED_BOOT_MAX_BLINKS 10

/* Same advertising parameters and data as ZMK's CHECKED_OPEN_ADV()
 * (app/src/ble.c, ZMK_ADV_CONN_NAME and zmk_ble_ad), so the host sees
 * exactly the same advertising as the stock firmware produces. */
#define CENTRAL_ADV_PARAM                                                                          \
    BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONNECTABLE | BT_LE_ADV_OPT_ONE_TIME | BT_LE_ADV_OPT_USE_NAME |  \
                        BT_LE_ADV_OPT_FORCE_NAME_IN_AD,                                            \
                    BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, NULL)

static const struct bt_data central_ad[] = {
    BT_DATA_BYTES(BT_DATA_GAP_APPEARANCE, 0xC1, 0x03),
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID16_SOME, 0x12, 0x18, /* HID Service */
                  0x0f, 0x18                       /* Battery Service */
                  ),
};

/* Status LED: same node the zmk-feature-status-led module drives
 * (boards/shields/torabo_tsuki_lp/torabo_tsuki_lp.dtsi, label status_led).
 * The module configures the pin; we only set it, never re-configure it. */
static const struct gpio_dt_spec led_gpio = GPIO_DT_SPEC_GET(DT_NODELABEL(status_led), gpios);

static void led_set(int value) {
    if (device_is_ready(led_gpio.port)) {
        gpio_pin_set_dt(&led_gpio, value);
    }
}

/* ---- Persistent record ------------------------------------------------ */

#define STATE_VERSION 1

struct central_adv_recovery_state {
    uint32_t total_restarts;
    uint32_t total_reconnects;
    uint32_t reported_restarts;
    uint32_t last_unconnected_sec;
    uint32_t last_uptime_sec;
    uint8_t last_profile;
    uint8_t version;
    uint8_t reserved[2];
};

static struct central_adv_recovery_state state = {
    .version = STATE_VERSION,
};

#if IS_ENABLED(CONFIG_SETTINGS)
static bool settings_ready;
static bool save_dirty;
static int64_t last_save_ms;

static void save_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(central_adv_save_work, save_work_handler);

static void schedule_save(void) {
    save_dirty = true;
    int64_t now = k_uptime_get();
    int64_t delay = CONFIG_ZMK_SETTINGS_SAVE_DEBOUNCE;

    /* Throttle flash writes to at most one per 10 minutes; the RAM totals
     * keep counting and are written together at the next save. */
    if (last_save_ms > 0 && now - last_save_ms < SAVE_MIN_INTERVAL_MS) {
        delay = MAX(delay, SAVE_MIN_INTERVAL_MS - (now - last_save_ms));
    }
    k_work_reschedule(&central_adv_save_work, K_MSEC(delay));
}

static void save_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (!save_dirty) {
        return;
    }
    int err = settings_save_one("central_adv_recovery/state", &state, sizeof(state));
    if (err) {
        LOG_WRN("Failed to save central adv recovery state (%d)", err);
        return;
    }
    save_dirty = false;
    last_save_ms = k_uptime_get();
}

static int state_settings_load_cb(const char *name, size_t len, settings_read_cb read_cb,
                                  void *cb_arg) {
    const char *next;

    if (settings_name_steq(name, "state", &next) && !next) {
        if (len != sizeof(state)) {
            LOG_WRN("Ignoring central adv recovery state with size %u", (unsigned int)len);
            return -EINVAL;
        }
        struct central_adv_recovery_state loaded;
        int rc = read_cb(cb_arg, &loaded, sizeof(loaded));
        if (rc < 0) {
            return rc;
        }
        if (loaded.version != STATE_VERSION) {
            LOG_WRN("Ignoring central adv recovery state version %u", loaded.version);
            return -EINVAL;
        }
        state = loaded;
        return 0;
    }
    return -ENOENT;
}

static int state_settings_commit_cb(void) {
    settings_ready = true;
    LOG_INF("Central adv recovery record: restarts %u, reconnects %u, reported %u, "
            "last profile %u, last unconnected %us, last uptime %us",
            state.total_restarts, state.total_reconnects, state.reported_restarts,
            state.last_profile, state.last_unconnected_sec, state.last_uptime_sec);
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(central_adv_recovery, "central_adv_recovery", NULL,
                               state_settings_load_cb, state_settings_commit_cb, NULL);
#else
static void schedule_save(void) {}
#endif /* IS_ENABLED(CONFIG_SETTINGS) */

/* ---- LED mark patterns ------------------------------------------------- */

enum led_pattern {
    LED_PATTERN_NONE,
    LED_PATTERN_RECOVERY,     /* 5 fast blinks x 2 sets: recovered */
    LED_PATTERN_NO_RECONNECT, /* 5 fast blinks x 1 set: restarted, no host yet */
    LED_PATTERN_BOOT_REPORT,  /* long blink + N fast blinks: restarts since last report */
};

static enum led_pattern led_current = LED_PATTERN_NONE;
static uint8_t led_boot_blinks;
static uint32_t led_boot_report_target;
static int led_step;
static bool led_pending_recovery;
static bool led_pending_no_reconnect;
static bool led_pending_boot_report;
static uint8_t led_pending_boot_blinks;
static uint32_t led_pending_boot_report_target;

/* Marks that still owe the user a completed LED pattern. These stay set
 * when a pattern is aborted by a disconnect, so the monitor queues the
 * mark again on the next connection instead of losing it. */
static bool recovery_mark_pending;
static bool boot_report_done;

static void led_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(central_adv_led_work, led_work_handler);

/* Returns the delay until the next step, or -1 when the pattern is done.
 * Each step toggles the LED; even steps turn it on, odd steps turn it off,
 * except the long first blink of the boot report. */
static int led_pattern_step(enum led_pattern pattern, int step) {
    switch (pattern) {
    case LED_PATTERN_RECOVERY:
    case LED_PATTERN_NO_RECONNECT: {
        int sets = (pattern == LED_PATTERN_RECOVERY) ? 2 : 1;
        int steps_per_set = 5 * 2;

        if (step >= sets * steps_per_set) {
            return -1;
        }
        if (step % 2 == 0) {
            led_set(1);
            return LED_BLINK_ON_MS;
        }
        led_set(0);
        /* Gap between the two sets. */
        if (pattern == LED_PATTERN_RECOVERY && step == steps_per_set - 1) {
            return LED_SET_GAP_MS;
        }
        return LED_BLINK_OFF_MS;
    }
    case LED_PATTERN_BOOT_REPORT:
        if (step == 0) {
            led_set(1);
            return LED_BOOT_LONG_ON_MS;
        }
        if (step == 1) {
            led_set(0);
            return LED_SET_GAP_MS;
        }
        if (step >= 2 + led_boot_blinks * 2) {
            return -1;
        }
        if (step % 2 == 0) {
            led_set(1);
            return LED_BLINK_ON_MS;
        }
        led_set(0);
        return LED_BLINK_OFF_MS;
    default:
        return -1;
    }
}

static void led_start_next(void) {
    if (led_pending_recovery) {
        led_pending_recovery = false;
        led_current = LED_PATTERN_RECOVERY;
    } else if (led_pending_no_reconnect) {
        led_pending_no_reconnect = false;
        led_current = LED_PATTERN_NO_RECONNECT;
    } else if (led_pending_boot_report) {
        led_pending_boot_report = false;
        led_boot_blinks = led_pending_boot_blinks;
        led_boot_report_target = led_pending_boot_report_target;
        led_current = LED_PATTERN_BOOT_REPORT;
    } else {
        led_current = LED_PATTERN_NONE;
        return;
    }
    led_step = 0;
    k_work_reschedule(&central_adv_led_work, K_NO_WAIT);
}

static bool led_pattern_queued_or_current(enum led_pattern pattern) {
    if (led_current == pattern) {
        return true;
    }
    switch (pattern) {
    case LED_PATTERN_RECOVERY:
        return led_pending_recovery;
    case LED_PATTERN_NO_RECONNECT:
        return led_pending_no_reconnect;
    case LED_PATTERN_BOOT_REPORT:
        return led_pending_boot_report;
    default:
        return false;
    }
}

static void led_queue(enum led_pattern pattern, uint8_t boot_blinks, uint32_t boot_report_target,
                      int64_t delay_ms) {
    switch (pattern) {
    case LED_PATTERN_RECOVERY:
        led_pending_recovery = true;
        break;
    case LED_PATTERN_NO_RECONNECT:
        led_pending_no_reconnect = true;
        break;
    case LED_PATTERN_BOOT_REPORT:
        led_pending_boot_report = true;
        led_pending_boot_blinks = boot_blinks;
        led_pending_boot_report_target = boot_report_target;
        break;
    default:
        return;
    }
    if (led_current == LED_PATTERN_NONE) {
        /* Reserve the slot so the delay is honoured; led_work_handler
         * picks the pending pattern up when it fires. */
        led_current = pattern;
        led_boot_blinks = boot_blinks;
        led_boot_report_target = boot_report_target;
        led_step = -1; /* waiting for the initial delay */
        if (pattern == LED_PATTERN_RECOVERY) {
            led_pending_recovery = false;
        } else if (pattern == LED_PATTERN_NO_RECONNECT) {
            led_pending_no_reconnect = false;
        } else {
            led_pending_boot_report = false;
        }
        k_work_reschedule(&central_adv_led_work, K_MSEC(delay_ms));
    }
}

static void led_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (led_current == LED_PATTERN_NONE) {
        led_start_next();
        return;
    }

    /* Abort the recovery / boot-report mark if the host dropped again.
     * The no-reconnect mark is shown while disconnected, so it runs. */
    if (led_current != LED_PATTERN_NO_RECONNECT && !zmk_ble_active_profile_is_connected()) {
        led_set(0);
        led_current = LED_PATTERN_NONE;
        led_start_next();
        return;
    }

    if (led_step < 0) {
        led_step = 0;
    }
    int delay = led_pattern_step(led_current, led_step);
    if (delay < 0) {
        led_set(0);
        /* Only a completed pattern counts as reported. An aborted one
         * (disconnect above) leaves the pending flags set, so the
         * monitor queues the mark again on the next connection. */
        if (led_current == LED_PATTERN_RECOVERY) {
            recovery_mark_pending = false;
        } else if (led_current == LED_PATTERN_BOOT_REPORT) {
            if (led_boot_report_target > state.reported_restarts) {
                state.reported_restarts = led_boot_report_target;
                schedule_save();
            }
            boot_report_done = state.total_restarts <= state.reported_restarts;
        }
        led_current = LED_PATTERN_NONE;
        if (led_pending_recovery || led_pending_no_reconnect || led_pending_boot_report) {
            k_work_reschedule(&central_adv_led_work, K_MSEC(LED_SET_GAP_MS));
        }
        return;
    }
    led_step++;
    k_work_reschedule(&central_adv_led_work, K_MSEC(delay));
}

/* ---- Monitor ------------------------------------------------------------ */

static int last_profile = -1;
static int64_t unconnected_since_ms = -1;
static int64_t recovery_pending_since_ms = -1;

static void monitor_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(central_adv_monitor_work, monitor_work_handler);

static void note_reconnected(void) {
    state.total_reconnects++;
    recovery_pending_since_ms = -1;
    recovery_mark_pending = true;
    LOG_INF("Host reconnected after advertising recovery (restarts %u, reconnects %u)",
            state.total_restarts, state.total_reconnects);
    schedule_save();
    led_queue(LED_PATTERN_RECOVERY, 0, 0, LED_MARK_DELAY_MS);
}

static void note_boot_report(void) {
    if (state.total_restarts <= state.reported_restarts) {
        boot_report_done = true;
        return;
    }
    if (led_pattern_queued_or_current(LED_PATTERN_BOOT_REPORT)) {
        return;
    }
    uint32_t fresh = state.total_restarts - state.reported_restarts;
    uint8_t blinks = (uint8_t)MIN(fresh, (uint32_t)LED_BOOT_MAX_BLINKS);

    /* reported_restarts advances only when the pattern completes
     * (led_work_handler), so a disconnect during the mark does not
     * consume the report. */
    LOG_INF("Advertising recovery happened %u time(s) since last report", fresh);
    led_queue(LED_PATTERN_BOOT_REPORT, blinks, state.total_restarts, LED_MARK_DELAY_MS);
}

static void try_restart_advertising(int profile, int64_t unconnected_ms) {
    int err = bt_le_adv_start(CENTRAL_ADV_PARAM, central_ad, ARRAY_SIZE(central_ad), NULL, 0);

    if (err == 0) {
        /* Advertising really had stopped: this is the evidence. */
        state.total_restarts++;
        state.last_profile = (uint8_t)profile;
        state.last_unconnected_sec =
            (uint32_t)MIN(unconnected_ms / 1000, (int64_t)UINT32_MAX);
        state.last_uptime_sec = (uint32_t)(k_uptime_get() / 1000);
        recovery_pending_since_ms = k_uptime_get();
        LOG_INF("Restarted host advertising on profile %d after %lld ms unconnected "
                "(restarts %u)",
                profile, unconnected_ms, state.total_restarts);
        schedule_save();
    } else if (err == -EALREADY) {
        LOG_DBG("Host advertising is already active");
    } else {
        LOG_WRN("Failed to restart host advertising (%d)", err);
    }
}

static void monitor_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    int profile = zmk_ble_active_profile_index();
    bool connected = zmk_ble_active_profile_is_connected();
    int64_t now = k_uptime_get();

    if (profile != last_profile) {
        /* Profile switch: restart the unconnected timer so the stock
         * update_advertising() gets to handle the switch first. A
         * recovery wait belongs to the profile it restarted on, so
         * switching away ends it without a reconnect mark. */
        last_profile = profile;
        unconnected_since_ms = connected ? -1 : now;
        if (recovery_pending_since_ms >= 0 && profile != state.last_profile) {
            recovery_pending_since_ms = -1;
        }
    }

    if (connected) {
        unconnected_since_ms = -1;
        if (recovery_pending_since_ms >= 0) {
            note_reconnected();
        } else if (recovery_mark_pending &&
                   !led_pattern_queued_or_current(LED_PATTERN_RECOVERY)) {
            /* The mark was aborted by a disconnect; show it now. */
            led_queue(LED_PATTERN_RECOVERY, 0, 0, LED_MARK_DELAY_MS);
        }
        if (!boot_report_done) {
            note_boot_report();
        }
    } else {
        if (unconnected_since_ms < 0) {
            unconnected_since_ms = now;
        }

        if (recovery_pending_since_ms >= 0 &&
            now - recovery_pending_since_ms >= RECONNECT_WAIT_MS) {
            /* Advertising came back but no host picked it up within 60s. */
            recovery_pending_since_ms = -1;
            LOG_INF("No host reconnected within %d ms after advertising recovery",
                    RECONNECT_WAIT_MS);
            led_queue(LED_PATTERN_NO_RECONNECT, 0, 0, 0);
        }

        bool held = zmk_activity_get_state() == ZMK_ACTIVITY_SLEEP || zmk_usb_is_hid_ready();
#if IS_ENABLED(CONFIG_SETTINGS)
        held = held || !settings_ready;
#endif
        int64_t unconnected_ms = now - unconnected_since_ms;

        if (!held && unconnected_ms >= UNCONNECTED_THRESHOLD_MS &&
            recovery_pending_since_ms < 0) {
            try_restart_advertising(profile, unconnected_ms);
        } else {
            LOG_DBG("Host profile %d unconnected for %lld ms (held %d)", profile,
                    unconnected_ms, (int)held);
        }
    }

    k_work_reschedule(&central_adv_monitor_work, K_MSEC(MONITOR_INTERVAL_MS));
}

static int central_adv_recovery_init(void) {
    k_work_reschedule(&central_adv_monitor_work, K_MSEC(MONITOR_INITIAL_DELAY_MS));
    LOG_INF("Central advertising recovery monitor started");
    return 0;
}

SYS_INIT(central_adv_recovery_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
