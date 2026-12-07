#include <sampled_contact/axis_compliance.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>

namespace {
void near(double value, double expected, double tolerance, const char* name) {
    if (!(std::abs(value - expected) <= tolerance)) {
        std::cerr << name << ": got " << value << ", expected " << expected << '\n';
        throw std::runtime_error(name);
    }
}

double stepResponse(double t) {
    // Analytic position for a 4 N step, M=2, B=40, K=200.
    return t <= 0 ? 0.0 : 0.02 * (1.0 - (1.0 + 10.0 * t) * std::exp(-10.0 * t));
}

void pulseResponse() {
    const sampled_contact::AxisCompliance model(2, 40, 200);
    sampled_contact::Motion offset, plant;
    const double dt = 0.008, mass = 3.0;
    double max_admittance_error = 0.0, max_impedance_error = 0.0;
    for (int i = 0; i < 375; ++i) {
        const double external = i < 125 ? 4.0 : 0.0;
        offset = model.admittanceStep(offset, external, dt);
        const double u = model.impedanceForce(plant, {}, 0.0, external, mass);
        const double a = (external + u) / mass;
        plant.position += plant.velocity * dt + 0.5 * a * dt * dt;
        plant.velocity += a * dt;
        const double t = (i + 1) * dt;
        const double exact = stepResponse(t) - stepResponse(t - 1.0);
        near(offset.position, exact, 0.00035, "admittance pulse (m)");
        near(plant.position, exact, 0.00035, "impedance pulse (m)");
        max_admittance_error = std::max(max_admittance_error, std::abs(offset.position - exact));
        max_impedance_error = std::max(max_impedance_error, std::abs(plant.position - exact));
    }
    std::cout << "Max pulse error (mm), admittance=" << 1000 * max_admittance_error
              << ", impedance=" << 1000 * max_impedance_error << '\n';
}

void mechanics() {
    const sampled_contact::AxisCompliance model(2, 40, 200);
    // With a moving reference and unequal masses the plant should realize the target ODE.
    const sampled_contact::Motion reference{0.12, -0.2}, measured{0.10, 0.05};
    const double u = model.impedanceForce(measured, reference, 0.7, -3.0, 5.0);
    const double a = (u - 3.0) / 5.0;
    near(2*(a - 0.7) + 40*(0.05 + 0.2) + 200*(0.10 - 0.12), -3.0, 1e-12,
         "moving reference dynamics");
    near(model.impedanceForce({0.01, 0}, {}, 0, 4, 2), -2, 1e-12,
         "spring restoring force");
    const auto equilibrium = model.admittanceStep({-0.02, 0}, -4, 0.019);
    near(equilibrium.position, -0.02, 1e-12, "negative static deflection");
    const sampled_contact::AxisCompliance free_mass(2, 0, 0);
    near(free_mass.admittanceStep({}, 4, 0.1).velocity, 0.2, 1e-12, "free mass");
}

void energyBalance() {
    const sampled_contact::AxisCompliance model(2, 40, 200);
    sampled_contact::Motion x{0.03, -0.4};
    auto energy = [](sampled_contact::Motion s) {
        return s.velocity*s.velocity + 100*s.position*s.position;
    };
    for (int i = 0; i < 200; ++i) {
        const double dt = i % 2 ? 0.008 : 0.021;
        const double f = 5.0 * std::sin(i * 0.13);
        const auto next = model.admittanceStep(x, f, dt);
        const double work = f * (next.position - x.position);
        if (!(energy(next) - energy(x) <= work + 1e-12)) {
            throw std::runtime_error("Discrete admittance energy exceeds supplied work");
        }
        x = next;
    }
}

void sampleAgeDamping() {
    const sampled_contact::SampleAgeCompliance policy(2, 40, 60, 200);
    sampled_contact::Motion offset{0.001, 0.012};
    for (int age : {0, 1, 1, 0}) {
        const double damping = age == 0 ? 40.0 : 60.0;
        const auto& controller = policy.forSampleAge(age);
        near(controller.impedanceForce(offset, {}, 0, 0, 2),
             -200*offset.position - damping*offset.velocity, 1e-12, "scheduled effort");
        const double v = (2*offset.velocity + 0.008*(1 - 200*offset.position))
                       / (2 + damping*0.008 + 200*0.008*0.008);
        const auto next = controller.admittanceStep(offset, 1, 0.008);
        near(next.velocity, v, 1e-12, "scheduled admittance velocity");
        near(next.position, offset.position+0.008*v, 1e-12, "state continuity");
        offset = next;
    }
    for (int age : {-1, 2}) {
        try { policy.forSampleAge(age); }
        catch (const std::invalid_argument&) { continue; }
        throw std::runtime_error("Unexpected sample age accepted");
    }
}
}

int main() {
    try {
        mechanics();
        pulseResponse();
        energyBalance();
        sampleAgeDamping();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
