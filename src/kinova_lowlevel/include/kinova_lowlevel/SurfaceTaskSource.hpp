#pragma once

/**
 * @file SurfaceTaskSource.hpp
 * @brief Scripted actions for the flat-surface runs: press and hold, or press and wipe.
 *
 * Stands in for the policy, like ScriptedSource, and emits the same Action the
 * policy will. Every phase after the approach is timed from FIRST CONTACT,
 * which the loop reports with onContact():
 *
 *   before contact         f_des = force, no tangential motion (the approach).
 *   contact .. +settle     f_des = force, no tangential motion (settle).
 *   wipe window            (wipe only) vx = A sin(2 pi (t - t0) / T) along task x,
 *                          for a whole number of periods.
 *   .. +hold_after         f_des = force, no tangential motion.
 *   after that             f_des = 0: the reflex backs off until contact is lost.
 *
 * Without contact the source keeps asking for the force and never wipes or
 * unloads.
 *
 * Integrating A sin(wt) from 0 gives (A/w)(1 - cos wt), which spans
 * [0, 2A/w] = [0, A T / pi]: the tool goes out one stroke along +x and comes
 * back to where it started each period. So A = pi * stroke / T.
 * Defaults: stroke 20 mm, T 12.5 s  ->  peak speed 5.03 mm/s.
 */

#include "kinova_lowlevel/ActionSource.hpp"

#include <cmath>
#include <limits>

namespace kinova_lowlevel {

struct SurfaceTaskProfile {
    double f_des_n       = 5.0;     ///< [N]  contact force to hold
    double settle_s      = 3.0;     ///< [s]  first contact -> wipe start
    int    wipe_periods  = 3;       ///< out-and-back strokes, whole periods
    double wipe_period_s = 12.5;    ///< [s]  one out-and-back stroke
    double stroke_m      = 0.020;   ///< [m]  excursion along task +x
    double hold_after_s  = 2.5;     ///< [s]  wipe end -> unload
};

class SurfaceTaskSource : public ActionSource {
public:
    /// @param wipe false = hold only (no tangential motion at any time).
    SurfaceTaskSource(const SurfaceTaskProfile& profile, bool wipe)
        : p_(profile), wipe_(wipe) {}

    /// Reports contact at time t [s]. Only the first call counts.
    void onContact(double t) {
        if (!std::isfinite(t_contact_)) t_contact_ = t;
    }

    Action at(double t) const override {
        Action a;
        a.f_des = p_.f_des_n;                                   // [N]
        if (!std::isfinite(t_contact_)) return a;               // still approaching

        if (t >= unloadStart()) {
            a.f_des = 0.0;
        } else if (wipe_ && t >= wipeStart() && t < wipeEnd()) {
            const double amp = kPi * p_.stroke_m / p_.wipe_period_s;               // [m/s]
            a.vx = amp * std::sin(2.0 * kPi * (t - wipeStart()) / p_.wipe_period_s);
        }
        return a;
    }

    /// [s] Phase boundaries; NaN until first contact.
    double wipeStart()   const { return t_contact_ + p_.settle_s; }
    double wipeEnd()     const { return wipeStart() + p_.wipe_periods * p_.wipe_period_s; }
    double unloadStart() const { return wipeEnd() + p_.hold_after_s; }

    const SurfaceTaskProfile& profile() const { return p_; }

private:
    static constexpr double kPi = 3.14159265358979323846;
    SurfaceTaskProfile p_;
    bool               wipe_;
    double             t_contact_ = std::numeric_limits<double>::quiet_NaN();   ///< [s]
};

}  // namespace kinova_lowlevel
