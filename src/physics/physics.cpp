#include "physics/physics.h"

namespace physics {

// ─────────────────────────────────────────────────────────────
// Gravitational Force Computation
// ─────────────────────────────────────────────────────────────

/**
 * @brief Computes pairwise gravitational forces using softened Newtonian gravity.
 */
void computeGravityForce(OrbitalSystem& sys) {
    const std::size_t N = sys.size;
    sys.zero_forces();  // Reset all forces

    for (int i = 0; i < N; ++i) {
        if (!sys.active[i]) continue;

        for (int j = i + 1; j < N; ++j) {
            if (!sys.active[j]) continue;

            Vec3 r = sys.pos[j] - sys.pos[i];

            // Softening to avoid singularities at small distances
            double softening = 1e-5;
            double distSqr = r.normSquared() + softening * softening;

            double forceMag = G * sys.mass[i] * sys.mass[j] / distSqr;
            Vec3 f = r.normalized() * forceMag;

            // Apply equal and opposite forces
            sys.force[i] += f;
            sys.force[j] -= f;
        }
    }
}


// ─────────────────────────────────────────────────────────────
// Collision Detection and Resolution
// ─────────────────────────────────────────────────────────────

/**
 * @brief Detects and resolves elastic collisions between bodies.
 */
void collisionDetection(OrbitalSystem& sys) {
    const std::size_t N = sys.size;

    for (int i = 0; i < N; ++i) {
        if (!sys.active[i]) continue;

        for (int j = i + 1; j < N; ++j) {
            if (!sys.active[j]) continue;

            Vec3 r = sys.pos[j] - sys.pos[i];
            double dist = r.norm();
            double minDist = sys.radius[i] + sys.radius[j];

            if (dist >= minDist) continue;

            Vec3 relVel = sys.vel[i] - sys.vel[j];
            Vec3 n = (dist > 0.0) ? r / dist : relVel.normalized();

            double vrel = dot(relVel, n);
            if (vrel > 0) continue; // Bodies are moving apart

            double m1 = sys.mass[i];
            double m2 = sys.mass[j];
            double e = 1.0; // Coefficient of restitution (elastic)

            double impulse = (1 + e) * vrel / (m1 + m2);

            sys.vel[i] -= n * impulse * m2;
            sys.vel[j] += n * impulse * m1;

            // Resolve penetration
            double penetration = minDist - dist;
            if (penetration > 0) {
                double totalMass = m1 + m2;
                Vec3 correction = n * (penetration / totalMass);

                sys.pos[i] -= correction * m2;
                sys.pos[j] += correction * m1;
            }
        }
    }
}


// ─────────────────────────────────────────────────────────────
// Center of Mass Computation
// ─────────────────────────────────────────────────────────────

/**
 * @brief Computes center of mass position of the system.
 */
void computeCenterOfMass(const OrbitalSystem& sys, Vec3& com) {
    double total_mass = 0.0;
    Vec3 sum;

    for (int i = 0; i < sys.size; ++i) {
        if (!sys.active[i]) continue;
        double m = sys.mass[i];
        total_mass += m;
        sum += sys.pos[i] * m;
    }

    com = (total_mass > 0.0) ? sum / total_mass : Vec3();
}


/**
 * @brief Computes center of mass position, velocity, and total mass.
 */
void computeCenterOfMassData(
    const OrbitalSystem& sys,
    Vec3& comPos,
    Vec3& comVel,
    double& totalMass
) {
    totalMass = 0.0;
    Vec3 sumPos, sumVel;

    for (int i = 0; i < sys.size; ++i) {
        if (!sys.active[i]) continue;
        double m = sys.mass[i];
        totalMass += m;
        sumPos += sys.pos[i] * m;
        sumVel += sys.vel[i] * m;
    }

    if (totalMass > 0.0) {
        comPos = sumPos / totalMass;
        comVel = sumVel / totalMass;
    } else {
        comPos.zero();
        comVel.zero();
    }
}


// ─────────────────────────────────────────────────────────────
// Velocity Initialization for Orbital Motion
// ─────────────────────────────────────────────────────────────

/**
 * @brief Rotates a vector around an axis by a given angle (Rodrigues' formula).
 */
Vec3 rotateAroundAxis(const Vec3& v, const Vec3& axis, double angle) {
    Vec3 k = axis.normalized();
    return v * std::cos(angle) +
           cross(k, v) * std::sin(angle) +
           k * dot(k, v) * (1 - std::cos(angle));
}


/**
 * @brief Initializes orbital velocities for bodies around their parents.
 */
void initVelocities(OrbitalSystem& sys, double eccentricity, bool useCom, bool debug) {
    Vec3 parentPos, parentVel;
    double parentMass;

    for (int i = 0; i < sys.size; ++i) {
        int parentId = sys.parentId[i];

        if (parentId == -1 && !useCom) continue;

        if (parentId == -1 && useCom) {
            computeCenterOfMassData(sys, parentPos, parentVel, parentMass);
        } else {
            parentPos  = sys.pos[parentId];
            parentVel  = sys.vel[parentId];
            parentMass = sys.mass[parentId];
        }

        Vec3 dVec = sys.pos[i] - parentPos;
        double r = dVec.norm();
        if (r == 0.0) continue;

        Vec3 rVec = dVec / r;

        // Compute orbital velocity magnitude
        double v_mag;
        if (eccentricity <= 0.0) {
            v_mag = std::sqrt(G * parentMass / r);
        } else {
            double r_peri = r;
            double a = r_peri / (1.0 - eccentricity);
            v_mag = std::sqrt(G * parentMass * (2.0 / r_peri - 1.0 / a));
        }

        // Compute tangential direction
        Vec3 up = std::abs(rVec.z) < 0.99 ? Vec3(0, 0, 1) : Vec3(0, 1, 0);
        Vec3 tVec = cross(rVec, up).normalized();

        // Apply inclination
        Vec3 inclinedVec = rotateAroundAxis(tVec, rVec, sys.inclination[i]);

        sys.vel[i] = parentVel + inclinedVec * v_mag;

        if (debug) {
            std::cout << "Body " << i
                      << " parent=" << parentId
                      << " r=" << r
                      << " e=" << eccentricity
                      << " inc=" << sys.inclination[i]
                      << " v_mag=" << v_mag
                      << " vel=" << sys.vel[i] << "\n";
        }
    }
}

}  // namespace physics
