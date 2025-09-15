#include "propulsionPool.h"

const std::array<FuelProperties, FUEL_TYPE_COUNT> fuel_db = {{
    {0.95, 70.85, 3500, "LH2/LOX"},
    {0.93, 810.0, 3670, "RP-1/LOX"},
    {0.90, 1650.0, 3400, "Solid Propellant"},
    {0.88, 880.0, 3200, "MMH/NTO"},
    {0.65, 5000.0, -1, "Xenon (Electric)"},
    {0.80, 1010.0, 1100, "Hydrazine"},
    {0.50, 1.225, 2000, "Air (Jet/Scramjet)"},
    {0.75, 19000.0, 3000, "Nuclear Fuel"}
}};


PropulsionPool::PropulsionPool(int count)
    : count(count),
      orbitID(count, -1),    
      fuelMass(count, -1),
      dryMass(count, -1),
      fuelType(count, -1),
      isp(count, -1),        
      thrust(count, -1),
      throttle(count, -1),
      actualThrust(count, -1),
      thrustDir(count, Vec3()),
      burnTime(count, -1)
{}

bool isPlanetary(ObjectType obj) {
    return obj == ObjectType::STAR || obj == ObjectType::PLANET || 
           obj == ObjectType::MOON || obj == ObjectType::STATIC;
}
PropulsionPool::PropulsionPool(OrbitalSystem& sys) {
    for (int i = 0; i < sys.size; ++i) {
        if (isPlanetary(sys.type[i])) continue;
        orbitID.push_back(i);
    }

    // Resize and initialize vectors
    count = static_cast<int>(orbitID.size());
    fuelMass.resize(count, -1);
    dryMass.resize(count, -1);
    fuelType.resize(count, -1);
    isp.resize(count, -1);
    thrust.resize(count, -1);
    throttle.resize(count, -1);
    actualThrust.resize(count, -1);
    thrustDir.resize(count, Vec3());
    burnTime.resize(count, -1);
}

void applyThrustForce(OrbitalSystem& sys, PropulsionPool& vehicles) {
    for (int i = 0; i < vehicles.count; ++i) {
        int orbitID = vehicles.orbitID[i];
        if (orbitID < 0 || orbitID >= (int)sys.size) continue; // Invalid object
        if (!sys.active[orbitID]) continue;                    // Object inactive
        if (vehicles.throttle[i] == 0 || vehicles.actualThrust[i] <= 1e-9) continue; // No thrust

        Vec3 dir = vehicles.thrustDir[i];
        double norm = dir.norm();
        if (norm < EPSILON) continue; // Invalid direction

        Vec3 f = (dir / norm) * vehicles.actualThrust[i];
        sys.force[orbitID] += f;
    }
}


void updatePropulsion(OrbitalSystem& sys, PropulsionPool& vehicles) {
    double dt = sys.stepSize;

    for (int i = 0; i < vehicles.count; ++i) {
        int orbitID = vehicles.orbitID[i];
        if (orbitID < 0 || orbitID >= (int)sys.size) continue;
        if (!sys.active[orbitID]) continue;

        int fuel_id = vehicles.fuelType[i];
        const FuelProperties& fuel = fuel_db[fuel_id];

        if (vehicles.isp[i] <= 1e-6) continue; // Avoid division by zero

        double actual_thrust = vehicles.thrust[i] * vehicles.throttle[i] * fuel.base_efficiency;
        double mass_flow = actual_thrust / (vehicles.isp[i] * g0);  // kg/s
        double fuel_used = mass_flow * dt;

        if (fuel_used > vehicles.fuelMass[i]) {
            fuel_used = vehicles.fuelMass[i];
            actual_thrust = fuel_used * (vehicles.isp[i] * g0) / dt;
        }

        vehicles.fuelMass[i] -= fuel_used;
        vehicles.burnTime[i] = (mass_flow > 1e-9) ? vehicles.fuelMass[i] / mass_flow : 0.0;
        sys.mass[orbitID] = vehicles.fuelMass[i] + vehicles.dryMass[i];
        vehicles.actualThrust[i] = actual_thrust;
    }
}

