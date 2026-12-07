#include <sampled_contact/axis_compliance.hpp>
#include <iomanip>
#include <iostream>

int main() {
    // Critically damped target, 8 ms sample period as in the UR experiments.
    const sampled_contact::AxisCompliance model(2.0, 40.0, 200.0);
    const double dt = 0.008;
    const double plant_mass = 3.0;
    sampled_contact::Motion offset, plant;
    std::cout << "t_s,external_N,admittance_command_m,impedance_actual_m,impedance_command_N\n";
    std::cout << std::fixed << std::setprecision(9);
    for (int i = 0; i < 500; ++i) {
        const double force = i >= 125 && i < 250 ? 4.0 : 0.0;
        const double command = model.impedanceForce(plant, {}, 0.0, force, plant_mass);
        offset = model.admittanceStep(offset, force, dt);
        // Exact propagation of a point mass under a zero-order-held force.
        const double acceleration = (command + force) / plant_mass;
        plant.position += plant.velocity * dt + 0.5 * acceleration * dt * dt;
        plant.velocity += acceleration * dt;
        // Timestamp and positions are at interval end, forces act over that interval.
        std::cout << (i + 1) * dt << ',' << force << ',' << offset.position << ','
                  << plant.position << ',' << command << '\n';
    }
}
