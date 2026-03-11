#pragma once

#include <vector>
#include <glad/glad.h>
#include <glm/glm.hpp>
#include "SPHParticle.h"

class SPHSystem {
public:
    // Particles (SoA - Structure of Arrays for cache performance)
    int numParticles;
    std::vector<glm::vec3> pos;
    std::vector<glm::vec3> vel;
    std::vector<glm::vec3> force;
    std::vector<float> density;
    std::vector<float> pressure;

    // SPH Parameters
    float MASS;
    float H;
    float GAS_CONST;
    float REST_DENSITY;
    float VISCOSITY;
    glm::vec3 GRAVITY;
    int targetParticleCount;

    // Precomputed kernel coefficients
    float POLY6_COEFF;
    float SPIKY_GRAD_COEFF;
    float VISC_LAP_COEFF;
    float H2;

    // Time step
    float DT;

    // Bounding box
    glm::vec3 boxMin;
    glm::vec3 boxMax;
    float WALL_STIFFNESS;
    float WALL_DAMPING;

    // Rendering
    unsigned int VAO, VBO;
    unsigned int boxVAO, boxVBO;

    // Current scenario
    int currentScenario;

    // --- Flat Grid Spatial Acceleration ---
    int gridDimX, gridDimY, gridDimZ;
    int totalCells;
    std::vector<int> cellStart;
    std::vector<int> cellEnd;
    std::vector<int> particleCell;

    // Temporary arrays for reordering
    std::vector<glm::vec3> tempPos;
    std::vector<glm::vec3> tempVel;

    // Constructor / Destructor
    SPHSystem();
    ~SPHSystem();

    void PrecomputeKernels();

    // Spatial grid
    void InitGrid();
    void BuildGridAndReorder();
    int CellIndex(int cx, int cy, int cz) const;
    void GetCellCoords(const glm::vec3& pos, int& cx, int& cy, int& cz) const;

    // Core SPH methods
    void ComputeDensityPressure();
    void ComputeForces();
    void Integrate();
    void Update();

    // Boundary
    void ApplyBoundaryForces();

    // Scene setup
    void Reset(int scenario);
    void InitBlobDrop();
    void InitDamBreak();
    void InitDoubleBlob();
    void AddParticle(glm::vec3 position, glm::vec3 velocity);

    // Rendering
    void InitGL();
    void Draw(unsigned int shaderProgram);
    void DrawBox(unsigned int shaderProgram);
};
