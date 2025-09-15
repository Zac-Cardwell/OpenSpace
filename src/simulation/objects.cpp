#include "objects.h"

OrbitalSystem::OrbitalSystem(int size)
    : size(size),
      stepSize(60.0),    
      parentId(size, -1),
      type(size, ObjectType::STATIC),
      active(size, false),
      pos(size),          
      vel(size),
      force(size),
      mass(size),
      radius(size),
      inclination(size)
{}

void OrbitalSystem::zero_forces(){
    for (Vec3& f : force) {
        f.zero();
    }
}

void OrbitalSystem::initRanInc(double maxInclination){
    std::default_random_engine rng(std::random_device{}());
    std::uniform_real_distribution<double> dist(0.0, maxInclination); // radians

    for (int i = 0; i <size; i++) {
        inclination[i] = dist(rng);
    }
}

void OrbitalSystem::initRandomPositions(double maxRadius) {
    std::default_random_engine rng(std::random_device{}());
    std::uniform_real_distribution<double> dist(-maxRadius, maxRadius);

    for (int i = 0; i < size; ++i) {
        pos[i] = Vec3{dist(rng), dist(rng), dist(rng)};
    }
}