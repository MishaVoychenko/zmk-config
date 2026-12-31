/*
 * SPDX-License-Identifier: MIT
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

#include <string.h>

LOG_MODULE_REGISTER(lily58_rgb, CONFIG_ZMK_LOG_LEVEL);

#if !DT_HAS_CHOSEN(zmk_underglow)
#error "A zmk,underglow chosen node must be declared"
#endif

#define STRIP_NODE DT_CHOSEN(zmk_underglow)
#define STRIP_PIXEL_COUNT DT_PROP(STRIP_NODE, chain_length)
#define LILY58_POSITION_COUNT 58
#define LILY58_REAR_LED_COUNT 6
#define RGB_FRAME_INTERVAL_MS 10
#define MAX_LED_BRIGHTNESS (CONFIG_ZMK_LILY58_RGB_BRIGHTNESS * 255 / 100)

BUILD_ASSERT(STRIP_PIXEL_COUNT == 35, "Lily58 per-key RGB expects 35 LEDs per half");

#define LILY58_IS_RIGHT_HALF (DT_PROP_OR(DT_NODELABEL(default_transform), col_offset, 0) == 6)

/* Values are 1-based physical LED numbers; zero means the position has no LED. */
static const uint8_t led_by_position[LILY58_POSITION_COUNT] = {
    [0] = 12,  [1] = 11,  [2] = 10,  [3] = 9,   [4] = 8,   [5] = 7,
    [6] = 7,   [7] = 8,   [8] = 9,   [9] = 10,  [10] = 11, [11] = 12,
    [12] = 13, [13] = 14, [14] = 15, [15] = 16, [16] = 17, [17] = 18,
    [18] = 18, [19] = 17, [20] = 16, [21] = 15, [22] = 14, [23] = 13,
    [24] = 24, [25] = 23, [26] = 22, [27] = 21, [28] = 20, [29] = 19,
    [30] = 19, [31] = 20, [32] = 21, [33] = 22, [34] = 23, [35] = 24,
    [36] = 25, [37] = 26, [38] = 27, [39] = 28, [40] = 29, [41] = 30,
    [42] = 35, [43] = 35, [44] = 30, [45] = 29, [46] = 28, [47] = 27,
    [48] = 26, [49] = 25, [50] = 34, [51] = 33, [52] = 32, [53] = 31,
    [54] = 31, [55] = 32, [56] = 33, [57] = 34,
};

static bool position_is_on_this_half(uint32_t position) {
    if (LILY58_IS_RIGHT_HALF) {
        return (position >= 6 && position < 12) || (position >= 18 && position < 24) ||
               (position >= 30 && position < 36) || (position >= 43 && position < 50) ||
               (position >= 54 && position < 58);
    }

    return position < 6 || (position >= 12 && position < 18) ||
           (position >= 24 && position < 30) || (position >= 36 && position < 43) ||
           (position >= 50 && position < 54);
}

struct key_led_state {
    bool pressed;
    bool fading;
    int64_t released_at;
};

static const struct device *led_strip;
static struct led_rgb pixels[STRIP_PIXEL_COUNT];
static struct key_led_state key_states[LILY58_POSITION_COUNT];
static struct k_spinlock key_states_lock;
#if IS_ENABLED(CONFIG_ZMK_LILY58_RGB_TEST_MODE)
static uint8_t diagnostic_led_number;
#endif

static void refresh_leds(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(refresh_work, refresh_leds);

static int refresh_leds_init(void) {
    led_strip = DEVICE_DT_GET(STRIP_NODE);
    if (!device_is_ready(led_strip)) {
        LOG_ERR("LED strip device is not ready");
        return -ENODEV;
    }

    int err;
#if IS_ENABLED(CONFIG_ZMK_LILY58_RGB_TEST_MODE)
    for (int i = 0; i < STRIP_PIXEL_COUNT; i++) {
        pixels[i].g = MAX_LED_BRIGHTNESS;
    }

    err = led_strip_update_rgb(led_strip, pixels, STRIP_PIXEL_COUNT);
    if (err < 0) {
        LOG_ERR("Failed to run the boot LED test (%d)", err);
        return err;
    }

    err = k_work_reschedule(&refresh_work, K_SECONDS(2));
#else
    err = k_work_reschedule(&refresh_work, K_NO_WAIT);
#endif
    if (err < 0) {
        LOG_ERR("Failed to schedule the initial LED update (%d)", err);
        return err;
    }
    return 0;
}

static void refresh_leds(struct k_work *work) {
    (void)work;

    struct key_led_state states[LILY58_POSITION_COUNT];
    const int64_t now = k_uptime_get();
    const k_spinlock_key_t key = k_spin_lock(&key_states_lock);
    memcpy(states, key_states, sizeof(states));
#if IS_ENABLED(CONFIG_ZMK_LILY58_RGB_TEST_MODE)
    const uint8_t diagnostic_led = diagnostic_led_number;
#endif
    k_spin_unlock(&key_states_lock, key);

    memset(pixels, 0, sizeof(pixels));

    for (int i = 0; i < LILY58_REAR_LED_COUNT; i++) {
        pixels[i].g = MAX_LED_BRIGHTNESS;
    }

    bool fading = false;
    for (int position = 0; position < LILY58_POSITION_COUNT; position++) {
        const uint8_t led_number = led_by_position[position];
        if (led_number == 0) {
            continue;
        }

        uint8_t brightness = 0;
        if (states[position].pressed) {
            brightness = MAX_LED_BRIGHTNESS;
        } else if (states[position].fading) {
            const int64_t elapsed = now - states[position].released_at;
            if (elapsed < CONFIG_ZMK_LILY58_RGB_FADE_MS) {
                const uint64_t remaining = CONFIG_ZMK_LILY58_RGB_FADE_MS - elapsed;
                const uint64_t fade_duration = CONFIG_ZMK_LILY58_RGB_FADE_MS;
                brightness = (uint8_t)(MAX_LED_BRIGHTNESS * remaining * remaining /
                                       (fade_duration * fade_duration));
                fading = true;
            }
        }

        pixels[led_number - 1].g = brightness;
    }

#if IS_ENABLED(CONFIG_ZMK_LILY58_RGB_TEST_MODE)
    if (diagnostic_led >= LILY58_REAR_LED_COUNT + 1 && diagnostic_led <= STRIP_PIXEL_COUNT) {
        pixels[diagnostic_led - 1].g = MAX_LED_BRIGHTNESS;
    }
#endif

    const int err = led_strip_update_rgb(led_strip, pixels, STRIP_PIXEL_COUNT);
    if (err < 0) {
        LOG_ERR("Failed to update the RGB strip (%d)", err);
    }

    if (fading) {
        const int err = k_work_reschedule(&refresh_work, K_MSEC(RGB_FRAME_INTERVAL_MS));
        if (err < 0) {
            LOG_ERR("Failed to schedule the next LED fade frame (%d)", err);
        }
    }
}

static int lily58_rgb_event_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *event = as_zmk_position_state_changed(eh);
    if (event == NULL || event->position >= LILY58_POSITION_COUNT) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    const bool mapped_position =
        position_is_on_this_half(event->position) && led_by_position[event->position] != 0;
    const k_spinlock_key_t key = k_spin_lock(&key_states_lock);
#if IS_ENABLED(CONFIG_ZMK_LILY58_RGB_TEST_MODE)
    diagnostic_led_number = event->state ? led_by_position[event->position] : 0;
#endif

    if (mapped_position) {
        if (event->state) {
            key_states[event->position].pressed = true;
            key_states[event->position].fading = false;
        } else if (key_states[event->position].pressed) {
            key_states[event->position].pressed = false;
            key_states[event->position].fading = true;
            key_states[event->position].released_at = k_uptime_get();
        }
    }
    k_spin_unlock(&key_states_lock, key);

#if !IS_ENABLED(CONFIG_ZMK_LILY58_RGB_TEST_MODE)
    if (!mapped_position) {
        return ZMK_EV_EVENT_BUBBLE;
    }
#endif

    const int err = k_work_reschedule(&refresh_work, K_NO_WAIT);
    if (err < 0) {
        LOG_ERR("Failed to schedule an LED update (%d)", err);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(lily58_rgb, lily58_rgb_event_listener);
ZMK_SUBSCRIPTION(lily58_rgb, zmk_position_state_changed);

SYS_INIT(refresh_leds_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
