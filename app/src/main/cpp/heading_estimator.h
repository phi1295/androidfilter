#pragma once

#include <cstddef>
#include <vector>

namespace androidfilter {

// Estimates the world-frame direction of travel from the shape of the
// walking motion itself, rather than from the dead-reckoned velocity vector
// or from the device's own orientation.
//
// Why not the velocity vector: PDR rescales the filter's existing velocity
// to a step-implied speed but keeps its direction, so any heading error
// already in that vector gets reasserted -- confidently, at full walking
// speed -- on every step. During a GPS gap that's a positive feedback loop:
// the drifted direction is exactly what PDR amplifies. Deriving direction
// from an independent signal breaks the loop.
//
// Why not device orientation: a phone that goes into a pocket, gets rotated,
// or is carried at an angle has no fixed relationship to the direction its
// owner is walking, so device pose alone can't supply travel heading.
//
// Method: over a sliding window of world-frame horizontal acceleration
// samples, the dominant axis of variance -- the first principal component --
// aligns with the direction of travel, because a walking body accelerates
// and decelerates along its direction of travel considerably more than it
// does laterally. Because the caller rotates each sample into WORLD frame
// through the attitude estimate before feeding it here, device pose never
// enters the result: pocketing or rotating the phone changes the body-frame
// reading but leaves the world-frame axis where it was. Heading accuracy is
// therefore bounded by the attitude estimate's yaw (i.e. the compass /
// platform rotation vector), not by accumulated velocity drift -- which is
// the point.
//
// PCA yields an *axis*, not a direction: +v and -v are equally valid
// principal components, so "which way along it" has to come from somewhere
// else. That's resolved either from an external absolute course
// (observeReferenceCourse -- GPS course-over-ground) or from continuity with
// a previously resolved heading. Until one of those exists, computeHeading
// reports no estimate rather than guessing, since a 180-degree-wrong heading
// is far worse than none.
//
// Limits worth knowing: needs a few steps of history to converge, so the
// first strides after starting (or after a sharp turn) lag reality; produces
// nothing while standing still, since there's no gait signal to read; and
// assumes body motion equals travel, so it does not describe an escalator,
// travelator, or vehicle carrying an otherwise-stationary walker.
class HeadingEstimator {
public:
    static constexpr std::size_t kDefaultWindowCapacity = 256;

    explicit HeadingEstimator(std::size_t windowCapacity = kDefaultWindowCapacity);

    // Adds one world-frame horizontal acceleration sample (m/s^2; ENU east
    // and north components, gravity already removed). O(1): the covariance
    // sums are maintained incrementally, with the oldest sample evicted once
    // the window is full, so this is safe to call at full IMU rate.
    void addSample(double eastAccel, double northAccel);

    // Supplies an independent absolute course (radians clockwise from north,
    // matching atan2(east, north)) to resolve the 180-degree ambiguity --
    // e.g. GPS course-over-ground while moving fast enough for it to be
    // meaningful. Also re-anchors an already-resolved heading, so a heading
    // that has flipped or wandered can be corrected whenever GPS returns.
    void observeReferenceCourse(double courseRad);

    // Writes the estimated world-frame travel heading (radians clockwise
    // from north) and returns true when the current window supports a
    // confident estimate: enough samples, a clearly dominant axis, enough
    // motion for that axis to be gait rather than sensor noise, and a
    // resolved 180-degree ambiguity. Returns false and leaves
    // `headingRadOut` untouched otherwise.
    //
    // Not const: a successful call records its own result as the reference
    // for disambiguating the next one.
    bool computeHeading(double& headingRadOut);

    // Forgets the accumulated window and any resolved heading.
    void reset();

    bool haveResolvedHeading() const { return haveResolvedHeading_; }

private:
    std::size_t capacity_;
    std::vector<double> east_;
    std::vector<double> north_;
    std::size_t writeIndex_ = 0;
    std::size_t count_ = 0;

    // Incrementally maintained so computeHeading is O(1) rather than
    // O(window) -- it runs once per step, but addSample runs per IMU sample.
    double sumEast_ = 0.0;
    double sumNorth_ = 0.0;
    double sumEastEast_ = 0.0;
    double sumNorthNorth_ = 0.0;
    double sumEastNorth_ = 0.0;

    bool haveResolvedHeading_ = false;
    double lastHeadingRad_ = 0.0;
};

} // namespace androidfilter
