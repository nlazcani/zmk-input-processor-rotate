/*
 * zmk,input-processor-rotate
 * Rotates REL_X/REL_Y pointer motion by a fixed integer angle (degrees).
 * In-place, paired-axis (stores last_x/last_y) - same approach as
 * cormoran/zmk-module-runtime-input-processor, no re-emission/recursion.
 * Integer sine table (no libm).
 */
#define DT_DRV_COMPAT zmk_input_processor_rotate

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <drivers/input_processor.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/* sin(deg) * 10000, deg = 0..90 */
static const int32_t sin_tbl[91] = {
    0, 175, 349, 523, 698, 872, 1045, 1219, 1392, 1564,
    1736, 1908, 2079, 2250, 2419, 2588, 2756, 2924, 3090, 3256,
    3420, 3584, 3746, 3907, 4067, 4226, 4384, 4540, 4695, 4848,
    5000, 5150, 5299, 5446, 5592, 5736, 5878, 6018, 6157, 6293,
    6428, 6561, 6691, 6820, 6947, 7071, 7193, 7314, 7431, 7547,
    7660, 7771, 7880, 7986, 8090, 8192, 8290, 8387, 8480, 8572,
    8660, 8746, 8829, 8910, 8988, 9063, 9135, 9205, 9272, 9336,
    9397, 9455, 9511, 9563, 9613, 9659, 9703, 9744, 9781, 9816,
    9848, 9877, 9903, 9925, 9945, 9962, 9976, 9986, 9994, 9998,
    10000,
};

/* returns sin(deg)*1000 for any integer deg */
static int32_t sin1000(int deg) {
    deg %= 360;
    if (deg < 0) deg += 360;
    int sign = 1;
    if (deg >= 180) { deg -= 180; sign = -1; }
    if (deg > 90) deg = 180 - deg;
    return sign * (sin_tbl[deg] / 10);
}
static inline int32_t cos1000(int deg) { return sin1000(deg + 90); }

struct rotate_config {
    int32_t angle;
};

struct rotate_data {
    int32_t cos_v; /* cos*1000 */
    int32_t sin_v; /* sin*1000 */
    int32_t last_x;
    int32_t last_y;
    bool has_x;
    bool has_y;
};

static int rotate_handle_event(const struct device *dev, struct input_event *event,
                               uint32_t param1, uint32_t param2,
                               struct zmk_input_processor_state *state) {
    const struct rotate_config *cfg = dev->config;
    struct rotate_data *data = dev->data;

    if (cfg->angle == 0 || event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    bool is_x = (event->code == INPUT_REL_X);
    bool is_y = (event->code == INPUT_REL_Y);
    if (!is_x && !is_y) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (is_x) {
        data->last_x = event->value;
        data->has_x = true;
        if (data->has_y) {
            event->value = (int16_t)((data->last_x * data->cos_v
                                      - data->last_y * data->sin_v) / 1000);
            data->has_y = false;
        } else {
            event->value = 0;
        }
    } else {
        data->last_y = event->value;
        data->has_y = true;
        if (data->has_x) {
            event->value = (int16_t)((data->last_x * data->sin_v
                                      + data->last_y * data->cos_v) / 1000);
            data->has_x = false;
        } else {
            event->value = 0;
        }
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int rotate_init(const struct device *dev) {
    const struct rotate_config *cfg = dev->config;
    struct rotate_data *data = dev->data;
    data->cos_v = cos1000(cfg->angle);
    data->sin_v = sin1000(cfg->angle);
    LOG_INF("rotate: angle=%d cos=%d sin=%d", cfg->angle, data->cos_v, data->sin_v);
    return 0;
}

static struct zmk_input_processor_driver_api rotate_driver_api = {
    .handle_event = rotate_handle_event,
};

#define ROTATE_INST(n)                                                              static struct rotate_data rotate_data_##n = {0};                              static const struct rotate_config rotate_config_##n = {                            .angle = DT_INST_PROP(n, angle),                                            };                                                                             DEVICE_DT_INST_DEFINE(n, rotate_init, NULL, &rotate_data_##n,                                         &rotate_config_##n, POST_KERNEL,                                                CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                                            &rotate_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ROTATE_INST)
