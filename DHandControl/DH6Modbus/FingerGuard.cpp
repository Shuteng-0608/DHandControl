#include "FingerGuard.h"
#include <algorithm>
#include <cmath>

namespace mh6 {
bool FingerLimits::valid() const {
    return forceControlEnabled &&
        (forceSign == 1 || forceSign == -1) && minimum >= 0 &&
        maximum <= 2000 && maximum > minimum && feedbackPositionToleranceSteps <= 100 &&
        releaseForceG > 0 && releaseForceG < contactForceG &&
        contactForceG <= holdForceG && holdForceG < limitForceG &&
        limitForceG < dangerForceG && dangerForceG <= 30000 &&
        continuousCurrentMa > 0 && continuousCurrentMa < tripCurrentMa &&
        maximumTemperatureC > 0 && maximumTemperatureC <= 80 &&
        std::isfinite(holdStepsPerSecondPerG) && holdStepsPerSecondPerG > 0 &&
        deadbandG < holdForceG - releaseForceG && speedStepsPerSecond > 0 &&
        maximumLeadSteps > 0 && maximumLeadSteps <= 100 && contactMs > 0 && releaseMs > 0 &&
        overCurrentMs > 0 && feedbackTimeoutMs >= 20 && feedbackTimeoutMs <= 500 &&
        (commandTimeoutMs == 0 || (commandTimeoutMs >= 100 && commandTimeoutMs <= 2000));
}
bool FingerLimits::feedbackPositionValid(int16_t position) const {
    // Feedback is measured encoder position, not a requested motion target.
    // Permit a small endpoint offset while retaining the protocol's hard bounds.
    const int32_t measured=position;
    return measured>=0 && measured<=2000 &&
        measured>=int32_t(minimum)-feedbackPositionToleranceSteps &&
        measured<=int32_t(maximum)+feedbackPositionToleranceSteps;
}
bool FingerGuard::timer(bool c, bool &pending, uint32_t &since, uint32_t now, uint16_t duration) {
    if (!c) { pending = false; return false; }
    if (!pending) { pending = true; since = now; }
    return uint32_t(now - since) >= duration;
}
void FingerGuard::fault(FingerReason cause) {
    state = FingerState::Fault; reason = cause;
}
void FingerGuard::setTarget(int16_t target, uint32_t now) {
    // Always replace the target; no queue and no latched pre-contact destination.
    const int16_t old = desired;
    desired = std::max(limits.minimum, std::min(limits.maximum, target));
    targetAt = now; ++targetGeneration; hasTarget = true;
    // The open endpoint is a position command even if encoder tolerance puts
    // feedback just below it. Never turn free_all/finger_free into force hold.
    if (desired == limits.minimum ||
        (hasFeedback && (desired < feedback.position ||
         (desired == feedback.position && desired < old)))) {
        urgentOpening = urgentOpening || !openingIntent || desired != old; openingIntent = true;
    } else if (desired > old) {
        openingIntent = false;
    }
}
void FingerGuard::observe(const FingerFeedback &sample, uint32_t now) {
    feedback = sample; feedbackAt = now; freshSample = true;
    if (!hasFeedback) { applied = sample.position; continuousApplied = applied; }
    hasFeedback = true;
    if (!limits.valid()) return;
    if (!limits.feedbackPositionValid(sample.position)) {
        fault(FingerReason::PositionInvalid); return;
    }
    if (sample.errors) { fault(FingerReason::DriverFault); return; }
    const int32_t force = int32_t(sample.forceG) * limits.forceSign;
    if (std::abs(int32_t(sample.forceG)) >= limits.dangerForceG) {
        fault(FingerReason::OverForce); return;
    }
    if (sample.temperatureC >= limits.maximumTemperatureC) {
        fault(FingerReason::OverTemperature); return;
    }
    if (sample.currentMa >= limits.tripCurrentMa ||
        timer(sample.currentMa > limits.continuousCurrentMa, currentPending, currentAt,
              now, limits.overCurrentMs)) {
        fault(FingerReason::OverCurrent); return;
    }
    if (state == FingerState::Fault) return;
    if (!hasTarget) { state = FingerState::Waiting; reason = FingerReason::None; return; }
    if (openingIntent) { contactPending = releasePending = false; return; }
    // A high load needs unloading even before the normal contact debounce expires.
    if (state != FingerState::Holding &&
        (force >= limits.limitForceG ||
         timer(force >= limits.contactForceG && desired >= sample.position,
               contactPending, contactAt, now, limits.contactMs))) {
        holdingCeiling = std::min(limits.maximum, int16_t(sample.position + limits.maximumLeadSteps));
        state = FingerState::Holding;
        applied = sample.position;
        continuousApplied = applied;
        releasePending = false;
    }
    if (state == FingerState::Holding &&
        timer(force < limits.releaseForceG, releasePending, releaseAt, now, limits.releaseMs)) {
        state = FingerState::Following; contactPending = false;
        applied = sample.position; continuousApplied = applied; decisionAt = now;
    }
}
void FingerGuard::communicationFault() { fault(FingerReason::Communication); }
bool FingerGuard::clearLatch() {
    if (!hasFeedback || feedback.errors || !limits.valid() ||
        !limits.feedbackPositionValid(feedback.position) ||
        std::abs(int32_t(feedback.forceG)) >= limits.contactForceG ||
        feedback.currentMa > limits.continuousCurrentMa ||
        feedback.temperatureC >= limits.maximumTemperatureC) return false;
    state = FingerState::Waiting; reason = FingerReason::None;
    hasTarget = false; urgentOpening = openingIntent = false;
    contactPending = releasePending = currentPending = false;
    applied = feedback.position; continuousApplied = applied;
    return true;
}
FingerAction FingerGuard::decide(uint32_t now, bool armed) {
    FingerAction action;
    if (!armed || !limits.valid()) { reason = FingerReason::Unconfigured; return action; }
    if (state == FingerState::Fault) { action.mode = 0xFD; return action; }
    if (!hasFeedback || uint32_t(now-feedbackAt) > limits.feedbackTimeoutMs) {
        state = FingerState::Stale; reason = FingerReason::FeedbackMissing;
        // Suspend motion when the local force observations stop.
        action.mode = hasTarget ? 0xFE : 0xFF; return action;
    }
    if (!hasTarget) return action;
    if (limits.commandTimeoutMs && uint32_t(now-targetAt) > limits.commandTimeoutMs) {
        // Optional command expiry. Zero keeps a one-shot target active.
        state = FingerState::Stale; reason = FingerReason::CommandExpired;
        commandExpired = true; expiredGeneration = targetGeneration; action.mode = 0xFE;
        return action;
    }
    if (state == FingerState::Stale || commandExpired) {
        if (commandExpired && limits.commandTimeoutMs && targetGeneration == expiredGeneration) {
            action.mode=0xFE; return action;
        }
        applied = feedback.position; continuousApplied = applied;
        state = FingerState::Following; commandExpired = false; decisionAt = now;
    }
    reason = FingerReason::None;
    uint32_t elapsed = decisionAt ? std::min(uint32_t(now-decisionAt),uint32_t(20)) : 20;
    const double step = double(limits.speedStepsPerSecond)*elapsed/1000.;
    const double measured = feedback.position;
    const double lead = limits.maximumLeadSteps;
    const double force = int32_t(feedback.forceG) * limits.forceSign;
    double ceiling = limits.maximum;
    if (openingIntent || desired < measured) {
        if (state != FingerState::Opening) continuousApplied = measured;
        state = FingerState::Opening;
        continuousApplied = std::min(continuousApplied, measured);
    } else if (state == FingerState::Holding) {
        ceiling = std::min(desired, holdingCeiling);
    } else {
        state = FingerState::Following;
    }
    if (freshSample) {
        decisionAt = now;
        // Integrate once per checked reply; never integrate a cached force twice.
        double change = desired - continuousApplied;
        if (state == FingerState::Holding) {
            const double error = limits.holdForceG - force;
            if (force >= limits.limitForceG)
                continuousApplied = std::min(continuousApplied, measured);
            change = std::abs(error) <= limits.deadbandG ? 0.0 :
                     limits.holdStepsPerSecondPerG * error * elapsed / 1000.0;
        } else if (state == FingerState::Following && force > limits.releaseForceG) {
            // Unload any stored position lead while confirming contact. As
            // load rises, taper closing speed to zero at the contact threshold.
            double approach = (limits.contactForceG - force) /
                              (limits.contactForceG - limits.releaseForceG);
            if (approach <= 0.0) {
                continuousApplied = std::min(continuousApplied, measured);
                approach = 0.0;
            } else {
                // Keep making progress below the threshold even at integer
                // encoder resolution; the last fifth is a slow approach.
                approach = std::max(0.2, approach);
            }
            change = std::min(desired - continuousApplied, step * approach);
        }
        continuousApplied += std::max(-step, std::min(step, change));
        freshSample = false;
    }
    // No windup at the operator goal, travel limits or measured lead envelope.
    continuousApplied = std::max(measured - lead, std::min(measured + lead, continuousApplied));
    if (state == FingerState::Holding) continuousApplied = std::min(continuousApplied, ceiling);
    continuousApplied = std::max(double(limits.minimum),
                                 std::min(double(limits.maximum), continuousApplied));
    applied = int16_t(std::lround(continuousApplied));
    action.mode = 0;
    action.target = applied;
    action.upper = int16_t(ceiling);
    nativeMode = action.mode; nativeUpper = action.upper;
    urgentOpening = false;
    return action;
}
}
