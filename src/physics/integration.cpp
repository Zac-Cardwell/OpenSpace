#include "physics/integration.h"

// ─────────────────────────────────────────────────────────────
// Leapfrog Integrator: Symplectic method for orbital dynamics
// ─────────────────────────────────────────────────────────────

void leapfrog_integrate_object(OrbitalSystem& sys) {
    double dt = sys.stepSize;

    // ── First half-kick: update velocity using current force
    for (int i = 0; i < sys.size; ++i) {
        if (sys.mass[i] <= 0.0) continue; // Skip massless objects
        sys.vel[i] += (sys.force[i] / sys.mass[i]) * 0.5 * dt;
    }

    // ── Drift: update position using updated velocity
    for (int i = 0; i < sys.size; ++i) {
        sys.pos[i] += sys.vel[i] * dt;
    }

    // ── Recompute forces at new positions
    physics::computeGravityForce(sys);

    // ── Final half-kick: update velocity again
    for (int i = 0; i < sys.size; ++i) {
        if (sys.mass[i] <= 0.0) continue;
        sys.vel[i] += (sys.force[i] / sys.mass[i]) * 0.5 * dt;
    }
}


// ─────────────────────────────────────────────────────────────
// Generic step function: integrates and applies physics updates
// ─────────────────────────────────────────────────────────────

void step(OrbitalSystem& sys) {
    // Initialize forces for first half-kick
    physics::computeGravityForce(sys);

    // Perform integration
    leapfrog_integrate_object(sys);

    // Apply post-integration physics (e.g. collisions)
    physics::collisionDetection(sys);
}


// ─────────────────────────────────────────────────────────────
// Step with diagnostics: returns conservation quantities
// ─────────────────────────────────────────────────────────────

SystemChecks stepWithChecks(OrbitalSystem& sys) {
    physics::computeGravityForce(sys);
    leapfrog_integrate_object(sys);
    physics::collisionDetection(sys);

    // Return energy, momentum, and angular momentum
    return computeChecks(sys);
}
