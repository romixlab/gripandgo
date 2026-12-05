/*
 * The micromouse solver contract for C and C++ solvers, ABI version 3.
 *
 * A solver is a shared library exporting the functions at the end of this header. The simulator runs it in a
 * solver host process of its own and calls `mm_init` once per run, then `mm_step` once per sensor tick.
 *
 * Every quantity is a fixed-point integer with its unit last in its name: `_um` micrometres, `_um_per_s`
 * micrometres per second, `_mm_per_s2` millimetres per second squared, `_urad` microradians, `_us` microseconds,
 * `_mg` milligrams, `_mn` millinewtons, `_g_mm2` gram square millimetres (10^-9 kg m^2), `_milli` thousandths.
 * The values are the same integers the Rust contract (`mm_api`) carries; `micromouse_units.h` converts them from
 * and to floats.
 *
 * Coordinates: origin at the south-west corner of cell (0, 0), x east, y north, heading 0 east, counter-clockwise
 * positive.
 */
#ifndef MICROMOUSE_API_H
#define MICROMOUSE_API_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MM_ABI_VERSION 3u

/** The most goal cells a run has. */
#define MM_GOALS_MAX 4u

/** The most posts a maze has, 256 by 256 for the largest maze of 255 cells a side, and the bytes of their flags. */
#define MM_POSTS_MAX 65536u
#define MM_POST_FLAG_BYTES_MAX (MM_POSTS_MAX / 8u)

/** The longest status line, in bytes, without its terminating NUL. */
#define MM_STATUS_LEN_MAX 63u

/** `mm_init` accepts the run. */
#define MM_OK 0
/** `mm_init` can't run this maze or robot. */
#define MM_UNSUPPORTED 1

/** One cell of the maze: column from the west, row from the south, both from 0. */
typedef struct MmCell {
    uint8_t col;
    uint8_t row;
} MmCell;

/** The robot's build. */
typedef struct MmRobot {
    int32_t length_um;
    int32_t width_um;
    /** Between the wheels' contact patches, across. */
    int32_t wheel_track_um;
    /** Between the axles, along. */
    int32_t wheelbase_um;
    uint32_t mass_mg;
    uint16_t mu_static_milli;
    uint16_t mu_kinetic_milli;
    /** The most force the motors give together, half at each wheel. */
    uint32_t motor_force_max_mn;
    /** The body's moment of inertia about its vertical axis through its centre of mass. */
    uint32_t yaw_inertia_g_mm2;
} MmRobot;

/**
 * The run's setup, passed to `mm_init`. Walls are not in it: the solver finds them with its sensors.
 */
typedef struct MmConfig {
    uint8_t maze_width;
    uint8_t maze_height;
    /** How many entries of `goals` are set, 1 to MM_GOALS_MAX. */
    uint8_t goal_count;
    MmCell start;
    MmCell goals[MM_GOALS_MAX];
    /** From one post's centre to the next. */
    int32_t cell_size_um;
    int32_t wall_thickness_um;
    /** Time between two `mm_step` calls. */
    uint32_t step_period_us;
    MmRobot robot;
    /**
     * One bit for each post, set where the maze lacks it; `mm_post_absent` reads it. Posts run row by row from the
     * south, west to east within a row, from 0 at the maze's south-west corner: post `row * (maze_width + 1) + col`
     * is bit `i % 8` of byte `i / 8`. No wall meets an absent post.
     */
    uint8_t absent_posts[MM_POST_FLAG_BYTES_MAX];
} MmConfig;

/** Whether the maze of `config` lacks the post at `col`, `row`; 0 for a post outside the maze. */
static inline int mm_post_absent(const MmConfig* config, uint32_t col, uint32_t row) {
    if (col > config->maze_width || row > config->maze_height) {
        return 0;
    }
    uint32_t i = row * ((uint32_t)config->maze_width + 1u) + col;
    return (config->absent_posts[i / 8u] >> (i % 8u)) & 1u;
}

/** The five rangefinders, from each sensor to the wall it sees. */
typedef struct MmRanges {
    int32_t front_um;       /*   0 degrees */
    int32_t front_left_um;  /* +45 degrees */
    int32_t front_right_um; /* -45 degrees */
    int32_t left_um;        /* +90 degrees */
    int32_t right_um;       /* -90 degrees */
} MmRanges;

/** Walls of the current cell the rangefinders see: 1 for a wall, 0 for none. */
typedef struct MmWalls {
    uint8_t front;
    uint8_t left;
    uint8_t right;
    uint8_t front_left;
    uint8_t front_right;
} MmWalls;

/** The gyroscope and accelerometer. */
typedef struct MmImu {
    /** Heading integrated from the gyroscope, not wrapped. */
    int32_t yaw_urad;
    int32_t yaw_rate_urad_per_s;
    /** Along the chassis, forward positive. */
    int32_t accel_long_mm_per_s2;
    /** Across the chassis, left positive. */
    int32_t accel_lat_mm_per_s2;
} MmImu;

/** Wheel encoders and the pose estimated from them. */
typedef struct MmOdometry {
    int32_t left_um;
    int32_t right_um;
    int32_t forward_speed_um_per_s;
    int32_t lateral_speed_um_per_s;
    int32_t x_um;
    int32_t y_um;
    MmCell cell;
} MmOdometry;

/** What the sensors read at one tick, passed to `mm_step`. */
typedef struct MmSensorFrame {
    /** Ticks since `mm_init`, from 0. */
    uint32_t tick;
    uint64_t time_us;
    MmRanges ranges;
    MmWalls walls;
    uint8_t slipping;
    uint8_t wall_contact;
    uint8_t in_goal;
    MmImu imu;
    MmOdometry odometry;
} MmSensorFrame;

/** What the wheels do until the next tick. */
typedef enum MmDriveMode {
    /** Turn toward `steer_urad` from the heading now and run at `speed_um_per_s`. */
    MM_DRIVE_VECTOR = 0,
    /** Run at `speed_um_per_s` while turning at `yaw_rate_urad_per_s`. */
    MM_DRIVE_TWIST = 1,
    /** Each wheel at its own speed. */
    MM_DRIVE_WHEELS = 2,
    /** Brake to a stop: the run is over. */
    MM_DRIVE_STOP = 3
} MmDriveMode;

/** The answer of `mm_step`. */
typedef struct MmCommand {
    uint32_t mode;               /* MmDriveMode */
    int32_t steer_urad;          /* VECTOR, left positive */
    int32_t speed_um_per_s;      /* VECTOR and TWIST */
    int32_t yaw_rate_urad_per_s; /* TWIST, counter-clockwise positive */
    int32_t left_um_per_s;       /* WHEELS */
    int32_t right_um_per_s;      /* WHEELS */
    int32_t accel_mm_per_s2;     /* acceleration limit, all but STOP */
    /** A line for people, UTF-8, NUL-terminated. */
    char status[MM_STATUS_LEN_MAX + 1];
} MmCommand;

/** What the solver is doing, for `mm_phase`. */
typedef enum MmPhase {
    MM_PHASE_IDLE = 0,
    MM_PHASE_EXPLORING = 1,
    MM_PHASE_RETURNING = 2,
    MM_PHASE_SPEED_RUN = 3,
    MM_PHASE_DONE = 4
} MmPhase;

/* ---------------- Helpers ---------------- */

/** Sets the status line to `msg`, cut to MM_STATUS_LEN_MAX bytes at a UTF-8 character boundary. */
static inline void mm_set_status(MmCommand* cmd, const char* msg) {
    size_t len = 0;
    if (msg) {
        while (len < MM_STATUS_LEN_MAX && msg[len] != '\0') {
            len++;
        }
        /* cut inside a character: drop the whole character, back to its lead byte */
        if (msg[len] != '\0') {
            while (len > 0 && ((unsigned char)msg[len] & 0xC0u) == 0x80u) {
                len--;
            }
        }
        memcpy(cmd->status, msg, len);
    }
    cmd->status[len] = '\0';
}

/** Turn toward `steer_urad` (left positive) and run at `speed_um_per_s`, accelerating at most `accel_mm_per_s2`. */
static inline MmCommand mm_cmd_vector(int32_t steer_urad, int32_t speed_um_per_s, int32_t accel_mm_per_s2,
                                      const char* status) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_VECTOR;
    cmd.steer_urad = steer_urad;
    cmd.speed_um_per_s = speed_um_per_s;
    cmd.accel_mm_per_s2 = accel_mm_per_s2;
    mm_set_status(&cmd, status);
    return cmd;
}

/** Run at `speed_um_per_s` while turning at `yaw_rate_urad_per_s` (counter-clockwise positive). */
static inline MmCommand mm_cmd_twist(int32_t speed_um_per_s, int32_t yaw_rate_urad_per_s, int32_t accel_mm_per_s2,
                                     const char* status) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_TWIST;
    cmd.speed_um_per_s = speed_um_per_s;
    cmd.yaw_rate_urad_per_s = yaw_rate_urad_per_s;
    cmd.accel_mm_per_s2 = accel_mm_per_s2;
    mm_set_status(&cmd, status);
    return cmd;
}

/** Drive the left and right wheels at their own speeds. */
static inline MmCommand mm_cmd_wheels(int32_t left_um_per_s, int32_t right_um_per_s, int32_t accel_mm_per_s2,
                                      const char* status) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_WHEELS;
    cmd.left_um_per_s = left_um_per_s;
    cmd.right_um_per_s = right_um_per_s;
    cmd.accel_mm_per_s2 = accel_mm_per_s2;
    mm_set_status(&cmd, status);
    return cmd;
}

/** Brake to a stop: the run is over. */
static inline MmCommand mm_cmd_stop(const char* status) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_STOP;
    mm_set_status(&cmd, status);
    return cmd;
}

/* ---------------- Functions a solver exports ---------------- */

/** Returns MM_ABI_VERSION. Required. */
uint32_t mm_abi_version(void);

/** The solver's name, valid for as long as the library is loaded. Optional: the file name stands in. */
const char* mm_algorithm_name(void);

/** Starts a run, and starts over on a later call. Returns MM_OK or MM_UNSUPPORTED. Required. */
int32_t mm_init(const MmConfig* config);

/** One control tick. Required. */
MmCommand mm_step(const MmSensorFrame* frame);

/** What the solver is doing now, an MmPhase. Optional. */
uint32_t mm_phase(void);

/** The cell the solver heads for at this tick. Optional. */
MmCell mm_target(void);

#ifdef __cplusplus
}
#endif

#endif /* MICROMOUSE_API_H */
