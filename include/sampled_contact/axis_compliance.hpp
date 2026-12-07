#pragma once

#include <cmath>
#include <stdexcept>

namespace sampled_contact {

// One translational axis in SI units. All inputs use the same axis and sign.
struct Motion {
    double position = 0.0;
    double velocity = 0.0;
};

class AxisCompliance {
public:
    AxisCompliance(double mass, double damping, double stiffness)
        : mass_(mass), damping_(damping), stiffness_(stiffness) {
        if (!std::isfinite(mass) || mass <= 0.0 ||
            !std::isfinite(damping) || damping < 0.0 ||
            !std::isfinite(stiffness) || stiffness < 0.0) {
            throw std::invalid_argument("Expected M > 0, B >= 0, K >= 0 (all finite)");
        }
    }

    // External force -> offset relative to a moving reference.
    // Backward Euler evaluates both damping and spring at the new state.
    Motion admittanceStep(Motion offset, double external_force, double dt) const {
        if (!std::isfinite(dt) || dt <= 0.0) {
            throw std::invalid_argument("Expected a positive finite time step");
        }
        validateMotion(offset, external_force);
        const double velocity =
            (mass_ * offset.velocity + dt * (external_force - stiffness_ * offset.position)) /
            (mass_ + dt * damping_ + dt * dt * stiffness_);
        return {offset.position + dt * velocity, velocity};
    }

    // Motion -> actuator force for a compensated force-driven axis:
    // plant_mass * x_ddot = actuator_force + external_force.
    double impedanceForce(Motion measured, Motion reference, double reference_acceleration,
                          double external_force, double plant_mass) const {
        validateMotion(measured, external_force);
        validateMotion(reference, reference_acceleration);
        if (!std::isfinite(plant_mass) || plant_mass <= 0.0) {
            throw std::invalid_argument("Expected a positive finite plant mass");
        }
        const double feedback = stiffness_ * (reference.position - measured.position)
                              + damping_ * (reference.velocity - measured.velocity);
        const double ratio = plant_mass / mass_;
        return plant_mass * reference_acceleration + ratio * feedback
             + (ratio - 1.0) * external_force;
    }

private:
    static void validateMotion(Motion motion, double input) {
        if (!std::isfinite(motion.position) || !std::isfinite(motion.velocity) ||
            !std::isfinite(input)) {
            throw std::invalid_argument("Expected finite motion and input");
        }
    }

    double mass_, damping_, stiffness_;
};

// Select the calibrated damping from the acquisition age of this force sample.
// The caller keeps the same Motion state across changes of sample age.
class SampleAgeCompliance {
public:
    SampleAgeCompliance(double mass, double fresh_damping, double stale_damping,
                        double stiffness)
        : fresh_(mass, fresh_damping, stiffness), stale_(mass, stale_damping, stiffness) {}

    const AxisCompliance& forSampleAge(int age_samples) const {
        if (age_samples == 0) return fresh_;
        if (age_samples == 1) return stale_;
        throw std::invalid_argument("Expected a force sample from this or the previous period");
    }

private:
    AxisCompliance fresh_, stale_;
};

}  // namespace sampled_contact
