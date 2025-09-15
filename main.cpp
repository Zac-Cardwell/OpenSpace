#include "visualize.h"
#include "objects.h"
#include "constants.h"
#include "physics.h"

void init_system(OrbitalSystem& sys){
    sys.pos[0] = Vec3();
    sys.vel[0] = Vec3();
    sys.force[0] = Vec3();
    sys.radius[0] = R_earth;
    sys.active[0] = true;
    sys.mass[0] = M_earth;

    sys.pos[1] = Vec3(3.844e8, 0, 0);
    sys.vel[1] = Vec3();
    sys.force[1] = Vec3();
    sys.radius[1] = R_moon;
    sys.active[1] = true;
    sys.mass[1] = M_moon;
    sys.parentId[1] = 0;

    sys.stepSize = 60;

    physics::initVelocities(sys, 0, false, true);
}

int main(){
    OrbitalSystem sys(2);
    init_system(sys);
    draw2D(sys);

    return 0;
}

// g++ -O2 -o _sim main.cpp /mnt/Linux_4TB_HDD/CodeProjects/Simulations/Orbit_Sim/OpenSpace/objects.cpp /mnt/Linux_4TB_HDD/CodeProjects/Simulations/Orbit_Sim/OpenSpace/physics.cpp /mnt/Linux_4TB_HDD/CodeProjects/Simulations/Orbit_Sim/OpenSpace/vec3.cpp /mnt/Linux_4TB_HDD/CodeProjects/Simulations/Orbit_Sim/OpenSpace/visualize.cpp /mnt/Linux_4TB_HDD/CodeProjects/Simulations/Orbit_Sim/OpenSpace/integration.cpp -lm -lglfw -lGLEW -lGL

// ./_sim