/**
 * C11 starter template for a micromouse solver.
 *
 * Reads the sensors of each tick (`MmSensorFrame`, fixed-point integers) and answers with a drive command. It
 * cruises down open corridors and turns toward the more open side when blocked: replace `mm_step` with your own
 * mapping and path planning.
 */

#include "micromouse_api.h"
#include "micromouse_units.h"

#define CRUISE_ACCEL_MM_PER_S2 4500
#define TURN_ACCEL_MM_PER_S2 5500

/*
 * The settings: the simulator shows them, sets them between runs and records them; the initializer holds the
 * defaults. Read them in mm_init.
 */
static struct {
    int32_t cruise_speed_um_per_s;
    int32_t front_free_um;
    bool centering;
} settings = {700000, 85000, true};

MM_SETTINGS(settings,
    MM_SETTING_SPEED(settings, cruise_speed_um_per_s, 200000, 2000000, "Speed down an open corridor."),
    MM_SETTING_LENGTH(settings, front_free_um, 40000, 180000,
        "Free range ahead that counts as an open corridor; less, and the robot turns."),
    MM_SETTING_BOOL(settings, centering, "Steer toward the middle between two side walls."))

/* Of this run, from the settings. */
static int32_t cruise_um_per_s;
static int32_t front_free_um;
static bool centering;

/* Set in mm_init from degrees, through micromouse_units.h. */
static int32_t steer_max_urad;
static int32_t turn_rate_urad_per_s;

uint32_t mm_abi_version(void) {
    return MM_ABI_VERSION;
}

const char* mm_algorithm_name(void) {
    return "C11 SDK Starter Template";
}

int32_t mm_init(const MmConfig* config) {
    (void)config; /* the maze size, goals and robot build are in config */
    cruise_um_per_s = settings.cruise_speed_um_per_s;
    front_free_um = settings.front_free_um;
    centering = settings.centering;
    if (!mm_deg_to_urad(18.0f, &steer_max_urad) || !mm_deg_to_urad(210.0f, &turn_rate_urad_per_s)) {
        return MM_UNSUPPORTED;
    }
    return MM_OK;
}

MmCommand mm_step(const MmSensorFrame* frame) {
    const MmRanges* r = &frame->ranges;
    if (frame->in_goal) {
        return mm_cmd_stop("Goal Reached!");
    }
    if (!frame->walls.front && r->front_um > front_free_um) {
        int32_t steer_urad = 0;
        if (centering && frame->walls.left && frame->walls.right) {
            /* steer toward the middle: 70 degrees per metre of offset, 1.2217 urad per um */
            int64_t steer = ((int64_t)r->left_um - r->right_um) * 12217 / 10000;
            if (steer > steer_max_urad) steer = steer_max_urad;
            if (steer < -steer_max_urad) steer = -steer_max_urad;
            steer_urad = (int32_t)steer;
        }
        return mm_cmd_vector(steer_urad, cruise_um_per_s, CRUISE_ACCEL_MM_PER_S2, "C Template: Forward");
    }
    int32_t rate = (r->left_um >= r->right_um) ? turn_rate_urad_per_s : -turn_rate_urad_per_s;
    return mm_cmd_twist(0, rate, TURN_ACCEL_MM_PER_S2, "C Template: Turn");
}
