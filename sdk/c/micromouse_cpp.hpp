/*
 * C++20 base class for micromouse solvers on the C contract of `micromouse_api.h`.
 */
#ifndef MICROMOUSE_CPP_HPP
#define MICROMOUSE_CPP_HPP

#include "micromouse_api.h"
#include <memory>

namespace mm {

/** A maze solver: one instance lives as long as the library, `init` starts each run over. */
class Solver {
public:
    virtual ~Solver() = default;
    /** The solver's name; the pointer must stay valid as long as the instance. */
    virtual const char* name() const { return "Custom C++ Solver"; }
    /** Starts a run: MM_OK, or MM_UNSUPPORTED for a maze or robot the solver can't run. */
    virtual int32_t init(const MmConfig& config) = 0;
    /** One control tick. */
    virtual MmCommand step(const MmSensorFrame& frame) = 0;
    /** What the solver is doing now. */
    virtual MmPhase phase() const { return MM_PHASE_IDLE; }
    /** The cell the solver heads for at this tick. */
    virtual MmCell target() const { return MmCell{0, 0}; }
};

/** The one instance of `SolverType`, made on first use. */
template <typename SolverType>
SolverType& instance() {
    static SolverType solver;
    return solver;
}

} // namespace mm

/** Exports a `mm::Solver` subclass through the C contract. */
#define MM_EXPORT_CPP_SOLVER(SolverType)                                                     \
    extern "C" uint32_t mm_abi_version(void) { return MM_ABI_VERSION; }                      \
    extern "C" const char* mm_algorithm_name(void) { return mm::instance<SolverType>().name(); } \
    extern "C" int32_t mm_init(const MmConfig* config) {                                     \
        return config ? mm::instance<SolverType>().init(*config) : MM_UNSUPPORTED;           \
    }                                                                                        \
    extern "C" MmCommand mm_step(const MmSensorFrame* frame) {                               \
        return frame ? mm::instance<SolverType>().step(*frame) : mm_cmd_stop("no frame");    \
    }                                                                                        \
    extern "C" uint32_t mm_phase(void) {                                                     \
        return static_cast<uint32_t>(mm::instance<SolverType>().phase());                    \
    }                                                                                        \
    extern "C" MmCell mm_target(void) { return mm::instance<SolverType>().target(); }

#endif /* MICROMOUSE_CPP_HPP */
