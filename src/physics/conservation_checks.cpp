#include "physics/conservation_checks.h"

// ─────────────────────────────────────────────────────────────
// Computes total mechanical energy (kinetic + potential)
// ─────────────────────────────────────────────────────────────

double computeTotalEnergy(const OrbitalSystem& sys) {
    double kinetic_energy = 0.0;
    double potential_energy = 0.0;

    for (int i = 0; i < sys.size; ++i) {
        // Kinetic energy: (1/2)mv²
        kinetic_energy += 0.5 * sys.mass[i] * sys.vel[i].normSquared();

        // Potential energy: sum over unique pairs
        for (int j = i + 1; j < sys.size; ++j) {
            Vec3 rij = sys.pos[i] - sys.pos[j];
            double distance = rij.norm();

            // Avoid division by zero
            if (distance > 1e-8) {
                potential_energy -= G * sys.mass[i] * sys.mass[j] / distance;
            }
        }
    }

    return kinetic_energy + potential_energy;
}


// ─────────────────────────────────────────────────────────────
// Computes total angular momentum about the origin
// ─────────────────────────────────────────────────────────────

double computeTotalAngularMomentum(const OrbitalSystem& sys) {
    Vec3 L;

    for (int i = 0; i < sys.size; ++i) {
        // Angular momentum: r × p = r × (mv)
        L += cross(sys.pos[i], sys.vel[i]) * sys.mass[i];
    }

    return L.norm(); // Return magnitude
}


// ─────────────────────────────────────────────────────────────
// Computes total linear momentum of the system
// ─────────────────────────────────────────────────────────────

double computeTotalLinearMomentum(const OrbitalSystem& sys) {
    Vec3 P;

    for (int i = 0; i < sys.size; ++i) {
        // Linear momentum: p = mv
        P += sys.vel[i] * sys.mass[i];
    }

    return P.norm(); // Return magnitude
}


// ─────────────────────────────────────────────────────────────
// Aggregates all conservation quantities into a single struct
// ─────────────────────────────────────────────────────────────

SystemChecks computeChecks(const OrbitalSystem& sys) {
    return {
        computeTotalEnergy(sys),
        computeTotalAngularMomentum(sys),
        computeTotalLinearMomentum(sys)
    };
}
