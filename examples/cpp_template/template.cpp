/**
 * C++20 starter template for a micromouse solver.
 *
 * Subclasses `mm::Solver` and exports it with `MM_EXPORT_CPP_SOLVER`. It cruises down open corridors and turns
 * toward the more open side when blocked: replace `step()` with your own mapping, flood fill or slalom.
 */

#include "micromouse_cpp.hpp"
#include "micromouse_units.h"
#include <algorithm>
#include <cstdint>

class StarterCppTemplate final : public mm::Solver {
public:
    const char* name() const override { return "C++20 SDK Starter Template"; }

    int32_t init(const MmConfig& config) override {
        (void)config; // the maze size, goals and robot build
        phase_ = MM_PHASE_EXPLORING;
        // the settings of this run, as the simulator set them between runs
        cruise_um_per_s_ = settings_.cruise_speed_um_per_s;
        steer_gain_deg_per_m_ = settings_.steer_gain_deg_per_m;
        // degrees in, the contract's integers out, rounded as the simulator rounds
        if (!mm_deg_to_urad(18.0f, &steer_max_urad_) || !mm_deg_to_urad(210.0f, &turn_rate_urad_per_s_)) {
            return MM_UNSUPPORTED;
        }
        return MM_OK;
    }

    MmCommand step(const MmSensorFrame& frame) override {
        const MmRanges& r = frame.ranges;
        if (frame.in_goal) {
            phase_ = MM_PHASE_DONE;
            return mm_cmd_stop("Goal Reached!");
        }
        if (!frame.walls.front && r.front_um > 85000) {
            int32_t steer_urad = 0;
            if (frame.walls.left && frame.walls.right) {
                // degrees per metre of offset between the walls
                const float steer_deg =
                    mm_from_micro(int64_t{r.left_um} - r.right_um) * static_cast<float>(steer_gain_deg_per_m_);
                int32_t urad = 0;
                if (mm_deg_to_urad(steer_deg, &urad)) {
                    steer_urad = std::clamp(urad, -steer_max_urad_, steer_max_urad_);
                }
            }
            return mm_cmd_vector(steer_urad, cruise_um_per_s_, 4800, "C++ Template: Forward");
        }
        const int32_t rate = r.left_um >= r.right_um ? turn_rate_urad_per_s_ : -turn_rate_urad_per_s_;
        return mm_cmd_twist(0, rate, 5500, "C++ Template: Turn");
    }

    MmPhase phase() const override { return phase_; }

    // The settings: the simulator shows them, sets them between runs and records them.
    const MmSettings* settings() override {
        static const MmSetting table[] = {
            MM_SETTING_SPEED(settings_, cruise_speed_um_per_s, 200000, 2000000, "Speed down an open corridor."),
            MM_SETTING_COUNT(settings_, steer_gain_deg_per_m, 0, 200,
                "Degrees of steering per metre off the middle between two side walls; 0 drives straight."),
        };
        static const MmSettings described = mm::settings_of(settings_, table);
        return &described;
    }

private:
    // the defaults
    struct Settings {
        int32_t cruise_speed_um_per_s = 750000;
        int32_t steer_gain_deg_per_m = 70;
    } settings_;

    MmPhase phase_ = MM_PHASE_IDLE;
    int32_t cruise_um_per_s_ = 0;
    int32_t steer_gain_deg_per_m_ = 0;
    int32_t steer_max_urad_ = 0;
    int32_t turn_rate_urad_per_s_ = 0;
};

MM_EXPORT_CPP_SOLVER(StarterCppTemplate)
