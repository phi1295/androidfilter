#pragma once

namespace androidfilter {

// Turns the compass into a *travel* heading by learning how the phone is held
// relative to the direction its owner walks.
//
// Android's TYPE_ROTATION_VECTOR is a 9-axis fusion that includes the
// magnetometer, so the device yaw it yields is referenced to magnetic north
// and does not drift the way an integrated gyro would. A logged walk confirms
// it: the mean offset between device yaw and GPS course was +13 degrees over
// the first half and +12 over the second, with no run-off in between.
//
// What the compass cannot know is that the phone is not pointed where its
// owner is going. That misalignment is the entire heading error, and on the
// same walk it decomposes cleanly:
//
//   device yaw vs GPS course, total        median 14.1 deg   p90 71.3
//   constant part (how it is held)                +12.7 deg
//   what remains after removing it         median  8.7 deg   p90 62.3
//
// So the constant part is worth roughly 5 degrees of the median error and is
// free to remove -- which is what this class does, learning it from GPS
// course whenever the walker is moving fast enough for course to mean
// anything, and applying it whenever GPS is gone.
//
// This beats the gait-derived heading it supplements. Head to head on the 109
// samples where both existed, device yaw was 14.2 degrees from GPS course at
// the median against the gait PCA's 25.6 -- so the compass, corrected for
// how the phone is carried, is the better travel heading despite being the
// less direct measurement of it.
//
// The limitation is honest and unavoidable: the offset is only observable
// while GPS is present. Re-gripping the phone mid-gap invalidates it with
// nothing available to notice, which is what the p90 above is made of. The
// spread is therefore tracked alongside the offset so callers can size their
// confidence rather than assume it.
class DeviceHeadingOffset {
public:
    // Feeds a GPS course observation. `deviceYawRad` and `courseRad` are both
    // radians clockwise from north. Call only when the fix's speed is high
    // enough for its course to be meaningful.
    //
    // Observations taken mid-turn are discarded -- see
    // kMaxCourseChangeForObservationRad.
    void observe(double deviceYawRad, double courseRad);

    // Travel heading implied by the current device yaw, radians clockwise
    // from north. Only meaningful once `haveOffset()`.
    double headingRad(double deviceYawRad) const;

    bool haveOffset() const { return observations_ > 0; }

    // Enough observations, and consistent enough, for the offset to be worth
    // acting on rather than merely recorded.
    bool confident() const;

    // The learned offset (device yaw minus travel heading), radians.
    double offsetRad() const { return offsetRad_; }

    // Running absolute deviation of observations about the offset, radians --
    // how steadily this phone is being carried. Feeds the uncertainty a
    // caller should attach to headingRad().
    //
    // Rises immediately on a single disagreeing observation and decays
    // slowly. A symmetric average lags the failure it is meant to catch: on a
    // logged walk the applied heading reached 159 degrees of error while this
    // still read 31 degrees and confident() still said yes, and the limit was
    // not crossed until nine seconds and several fixes later. Being briefly
    // over-cautious costs a fallback to the gait heading; being briefly
    // over-confident sent the reported position the opposite way down the
    // street.
    double spreadRad() const { return spreadRad_; }

    void reset();

    // Observations before the offset is acted on. At roughly 1 Hz while
    // walking this is a few seconds, short enough to be ready before a gap
    // starts and long enough that one bad course reading cannot define it.
    static constexpr int kMinObservations = 10;
    // Beyond this much scatter the phone is being handled too freely for a
    // single offset to describe it, and asserting one would be worse than
    // declining. 45 degrees is already a poor heading; past it the constant
    // model has clearly failed.
    static constexpr double kMaxUsableSpreadRad = 0.785; // 45 degrees
    // Averaging time constant, in observations. Long enough to reject the
    // scatter of individual GPS courses, short enough to follow a genuine
    // change of grip within a few seconds of walking.
    static constexpr double kOffsetTimeConstantObservations = 20.0;

    // Largest course change between consecutive observations that still
    // yields a usable pairing.
    //
    // A GPS course is an average over the second before the fix; the device
    // yaw is instantaneous. While turning, the two describe different moments
    // and their difference is not the carry angle at all -- it is mostly the
    // turn. Folding those in corrupts the offset precisely when the walker
    // changes direction, which is when a wrong heading does the most damage.
    //
    // A turn does not change how the phone is held, so there is nothing to
    // learn during one: skipping simply holds the offset that was fitted on
    // the straight before it. 15 degrees between 1 Hz fixes is a brisk turn
    // and still far above the few degrees of course jitter a straight walk
    // shows.
    static constexpr double kMaxCourseChangeForObservationRad = 0.26; // ~15 degrees

    // Disagreement large enough to discredit the offset even when the
    // observation was too turn-y to learn from.
    //
    // Skipping mid-turn observations entirely protects the offset, but it
    // also blinds the confidence check for as long as the turn lasts -- and a
    // walker who changes grip while turning does both at once. The course/yaw
    // timing mismatch a turn produces is bounded by the turn itself: a second
    // of course lag at even a brisk 60 deg/s accounts for about 60 degrees.
    // Beyond 90 there is no turn rate that explains it, so the carry angle
    // must have changed, and the offset is no longer describing anything.
    static constexpr double kDiscreditingDisagreementRad = 1.57; // 90 degrees

private:
    double offsetRad_ = 0.0;
    double spreadRad_ = 0.0;
    int observations_ = 0;
    bool havePreviousCourse_ = false;
    double previousCourseRad_ = 0.0;
};

} // namespace androidfilter
