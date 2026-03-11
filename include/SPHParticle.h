#pragma once

#include <glm/glm.hpp>

struct SPHParticle {
    glm::vec3 position;
    glm::vec3 velocity;
    glm::vec3 force;
    float density;
    float pressure;
};
