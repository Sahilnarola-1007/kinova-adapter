#include "kinova_lowlevel/PhaseDetector.hpp"

#include <cmath>
#include <stdexcept>

namespace kinova_lowlevel {

PhaseDetector::PhaseDetector(const PhaseParams& params)
    : p_(params)
{
    if (!std::isfinite(p_.lead_m) || !std::isfinite(p_.seat_m) ||
        !std::isfinite(p_.insert_margin_m) || !std::isfinite(p_.insert_hyst_m) ||
        !std::isfinite(p_.seat_tol_m))
        throw std::invalid_argument("PhaseDetector: non-finite parameter");
    if (p_.lead_m < 0.0)
        throw std::invalid_argument("PhaseDetector: lead_m < 0");
    // The SEATED line must lie beyond the INSERT entry line, or a plug could be
    // seated without ever having been inserted.
    if (p_.seat_m <= p_.lead_m + p_.insert_margin_m + p_.seat_tol_m)
        throw std::invalid_argument("PhaseDetector: seat_m <= lead_m + insert_margin_m + seat_tol_m");
    if (p_.contact_on_cycles == 0 || p_.contact_off_cycles == 0 ||
        p_.insert_cycles == 0 || p_.seat_cycles == 0)
        throw std::invalid_argument("PhaseDetector: a cycle count is 0");
}

Phase PhaseDetector::update(bool in_contact, double depth_m)
{
    contact_entered_ = false;
    if (phase_ == Phase::SEATED) return phase_;

    if (!std::isfinite(depth_m))
    {
        resetCounters();
        return phase_;
    }

    // A counter counts consecutive cycles: it restarts at 0 whenever its condition breaks.
    auto count = [](uint32_t& c, bool cond) { c = cond ? c + 1 : 0; };

    switch (phase_)
    {
    case Phase::APPROACH:
        count(on_count_, in_contact);
        if (on_count_ >= p_.contact_on_cycles) enter(Phase::CONTACT);
        break;

    case Phase::CONTACT:
        count(insert_count_, depth_m >= p_.lead_m + p_.insert_margin_m);
        count(off_count_, !in_contact);
        if (insert_count_ >= p_.insert_cycles)       enter(Phase::INSERT);
        else if (off_count_ >= p_.contact_off_cycles) enter(Phase::APPROACH);
        break;

    case Phase::INSERT:
        // The two lines cannot both hold: the constructor puts the seat line beyond
        // the entry line, which lies beyond the exit line.
        count(seat_count_, depth_m >= p_.seat_m - p_.seat_tol_m);
        count(exit_count_, depth_m < p_.lead_m + p_.insert_margin_m - p_.insert_hyst_m);
        if (seat_count_ >= p_.seat_cycles)        enter(Phase::SEATED);
        else if (exit_count_ >= p_.insert_cycles) enter(Phase::CONTACT);
        break;

    case Phase::SEATED:
        break;
    }
    return phase_;
}

void PhaseDetector::enter(Phase next)
{
    contact_entered_ = (phase_ == Phase::APPROACH && next == Phase::CONTACT);
    phase_ = next;
    resetCounters();
}

void PhaseDetector::resetCounters()
{
    on_count_ = off_count_ = insert_count_ = exit_count_ = seat_count_ = 0;
}

}  // namespace kinova_lowlevel
