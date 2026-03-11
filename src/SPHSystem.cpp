#include "SPHSystem.h"
#include <cmath>
#include <iostream>
#include <algorithm>
#include <numeric>

#ifdef _OPENMP
#include <omp.h>
#endif

static const float PI = 3.14159265358979323846f;

// ============================================================
// Constructor
// ============================================================
SPHSystem::SPHSystem() {
    MASS = 0.02f;
    H = 0.16f;
    GAS_CONST = 1500.0f;
    REST_DENSITY = 0.0f;
    VISCOSITY = 8.0f;
    GRAVITY = glm::vec3(0.0f, -9.81f, 0.0f);
    DT = 0.002f;
    targetParticleCount = 10000;
    numParticles = 0;

    boxMin = glm::vec3(-1.0f, 0.0f, -1.0f);
    boxMax = glm::vec3(1.0f, 3.0f, 1.0f);
    WALL_STIFFNESS = 10000.0f;
    WALL_DAMPING = 128.0f;

    currentScenario = 1;
    VAO = VBO = 0;
    boxVAO = boxVBO = 0;

    PrecomputeKernels();
    InitGrid();
    InitGL();
    Reset(1);
}

SPHSystem::~SPHSystem() {
    if (VAO) glDeleteVertexArrays(1, &VAO);
    if (VBO) glDeleteBuffers(1, &VBO);
    if (boxVAO) glDeleteVertexArrays(1, &boxVAO);
    if (boxVBO) glDeleteBuffers(1, &boxVBO);
}

void SPHSystem::PrecomputeKernels() {
    H2 = H * H;
    float h3 = H * H * H;
    float h6 = h3 * h3;
    float h9 = h6 * h3;
    POLY6_COEFF = 315.0f / (64.0f * PI * h9);
    SPIKY_GRAD_COEFF = -45.0f / (PI * h6);
    VISC_LAP_COEFF = 45.0f / (PI * h6);
}

// ============================================================
// Helper: add a particle
// ============================================================
void SPHSystem::AddParticle(glm::vec3 position, glm::vec3 velocity) {
    pos.push_back(position);
    vel.push_back(velocity);
    force.push_back(glm::vec3(0.0f));
    density.push_back(0.0f);
    pressure.push_back(0.0f);
    numParticles++;
}

// ============================================================
// Flat Grid
// ============================================================
void SPHSystem::InitGrid() {
    glm::vec3 gridSize = boxMax - boxMin;
    gridDimX = (int)ceilf(gridSize.x / H) + 2;
    gridDimY = (int)ceilf(gridSize.y / H) + 2;
    gridDimZ = (int)ceilf(gridSize.z / H) + 2;
    totalCells = gridDimX * gridDimY * gridDimZ;
    cellStart.resize(totalCells + 1);
    cellEnd.resize(totalCells + 1);
}

int SPHSystem::CellIndex(int cx, int cy, int cz) const {
    cx = std::max(0, std::min(cx, gridDimX - 1));
    cy = std::max(0, std::min(cy, gridDimY - 1));
    cz = std::max(0, std::min(cz, gridDimZ - 1));
    return cx + cy * gridDimX + cz * gridDimX * gridDimY;
}

void SPHSystem::GetCellCoords(const glm::vec3& p, int& cx, int& cy, int& cz) const {
    cx = (int)floorf((p.x - boxMin.x) / H) + 1;
    cy = (int)floorf((p.y - boxMin.y) / H) + 1;
    cz = (int)floorf((p.z - boxMin.z) / H) + 1;
    cx = std::max(0, std::min(cx, gridDimX - 1));
    cy = std::max(0, std::min(cy, gridDimY - 1));
    cz = std::max(0, std::min(cz, gridDimZ - 1));
}

// ============================================================
// Build grid + physically reorder particles by cell
// ============================================================
void SPHSystem::BuildGridAndReorder() {
    int n = numParticles;
    particleCell.resize(n);

    // 1. Clear cell counts
    std::fill(cellStart.begin(), cellStart.end(), 0);

    // 2. Compute cell for each particle and count
    for (int i = 0; i < n; i++) {
        int cx, cy, cz;
        GetCellCoords(pos[i], cx, cy, cz);
        particleCell[i] = CellIndex(cx, cy, cz);
        cellStart[particleCell[i]]++;
    }

    // 3. Prefix sum
    int sum = 0;
    for (int i = 0; i < totalCells; i++) {
        int count = cellStart[i];
        cellStart[i] = sum;
        cellEnd[i] = sum;
        sum += count;
    }
    cellStart[totalCells] = sum;
    cellEnd[totalCells] = sum;

    // 4. Reorder particles by cell into temp arrays
    tempPos.resize(n);
    tempVel.resize(n);
    for (int i = 0; i < n; i++) {
        int cell = particleCell[i];
        int dest = cellEnd[cell];
        tempPos[dest] = pos[i];
        tempVel[dest] = vel[i];
        cellEnd[cell]++;
    }

    // 5. Swap back
    std::swap(pos, tempPos);
    std::swap(vel, tempVel);
}

// ============================================================
// SPH Step 1: Density + Pressure
// ============================================================
void SPHSystem::ComputeDensityPressure() {
    int n = numParticles;

    #pragma omp parallel for schedule(dynamic, 128)
    for (int i = 0; i < n; i++) {
        float d = MASS * POLY6_COEFF * H2 * H2 * H2; // self

        int cx, cy, cz;
        GetCellCoords(pos[i], cx, cy, cz);

        for (int dz = -1; dz <= 1; dz++) {
            int nz = cz + dz;
            if (nz < 0 || nz >= gridDimZ) continue;
            for (int dy = -1; dy <= 1; dy++) {
                int ny = cy + dy;
                if (ny < 0 || ny >= gridDimY) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    int nx = cx + dx;
                    if (nx < 0 || nx >= gridDimX) continue;

                    int cell = CellIndex(nx, ny, nz);
                    int end = cellEnd[cell];
                    for (int j = cellStart[cell]; j < end; j++) {
                        if (j == i) continue;
                        float rx = pos[i].x - pos[j].x;
                        float ry = pos[i].y - pos[j].y;
                        float rz = pos[i].z - pos[j].z;
                        float r2 = rx*rx + ry*ry + rz*rz;
                        if (r2 < H2) {
                            float diff = H2 - r2;
                            d += MASS * POLY6_COEFF * diff * diff * diff;
                        }
                    }
                }
            }
        }

        density[i] = d;
        if (density[i] < REST_DENSITY * 0.01f)
            density[i] = REST_DENSITY * 0.01f;
        pressure[i] = GAS_CONST * (density[i] - REST_DENSITY);
    }
}

// ============================================================
// SPH Step 2: Forces
// ============================================================
void SPHSystem::ComputeForces() {
    int n = numParticles;

    #pragma omp parallel for schedule(dynamic, 128)
    for (int i = 0; i < n; i++) {
        float fpx = 0.0f, fpy = 0.0f, fpz = 0.0f;
        float fvx = 0.0f, fvy = 0.0f, fvz = 0.0f;

        int cx, cy, cz;
        GetCellCoords(pos[i], cx, cy, cz);

        float pi_press = pressure[i];
        float pi_vx = vel[i].x, pi_vy = vel[i].y, pi_vz = vel[i].z;

        for (int dz = -1; dz <= 1; dz++) {
            int nz = cz + dz;
            if (nz < 0 || nz >= gridDimZ) continue;
            for (int dy = -1; dy <= 1; dy++) {
                int ny = cy + dy;
                if (ny < 0 || ny >= gridDimY) continue;
                for (int dx = -1; dx <= 1; dx++) {
                    int nx = cx + dx;
                    if (nx < 0 || nx >= gridDimX) continue;

                    int cell = CellIndex(nx, ny, nz);
                    int end = cellEnd[cell];
                    for (int j = cellStart[cell]; j < end; j++) {
                        if (j == i) continue;

                        float rx = pos[i].x - pos[j].x;
                        float ry = pos[i].y - pos[j].y;
                        float rz = pos[i].z - pos[j].z;
                        float r2 = rx*rx + ry*ry + rz*rz;

                        if (r2 < H2 && r2 > 1e-12f) {
                            float r = sqrtf(r2);
                            float invR = 1.0f / r;
                            float dirx = rx * invR;
                            float diry = ry * invR;
                            float dirz = rz * invR;
                            float diff = H - r;
                            float invDensJ = 1.0f / density[j];

                            // Pressure
                            float pAvg = (pi_press + pressure[j]) * 0.5f;
                            float pCoeff = -MASS * pAvg * invDensJ * SPIKY_GRAD_COEFF * diff * diff;
                            fpx += dirx * pCoeff;
                            fpy += diry * pCoeff;
                            fpz += dirz * pCoeff;

                            // Viscosity
                            float vCoeff = VISCOSITY * MASS * invDensJ * VISC_LAP_COEFF * diff;
                            fvx += vCoeff * (vel[j].x - pi_vx);
                            fvy += vCoeff * (vel[j].y - pi_vy);
                            fvz += vCoeff * (vel[j].z - pi_vz);
                        }
                    }
                }
            }
        }

        // Gravity
        float gx = GRAVITY.x * density[i];
        float gy = GRAVITY.y * density[i];
        float gz = GRAVITY.z * density[i];

        force[i] = glm::vec3(fpx + fvx + gx, fpy + fvy + gy, fpz + fvz + gz);
    }
}

// ============================================================
// Boundary spring repulsion
// ============================================================
void SPHSystem::ApplyBoundaryForces() {
    float range = 0.1f; // fixed small range so particles touch walls
    #pragma omp parallel for
    for (int i = 0; i < numParticles; i++) {
        float d;
        d = pos[i].y - boxMin.y;
        if (d < range) force[i].y += WALL_STIFFNESS * (range - d) - WALL_DAMPING * vel[i].y;
        d = boxMax.y - pos[i].y;
        if (d < range) force[i].y -= WALL_STIFFNESS * (range - d) + WALL_DAMPING * vel[i].y;
        d = pos[i].x - boxMin.x;
        if (d < range) force[i].x += WALL_STIFFNESS * (range - d) - WALL_DAMPING * vel[i].x;
        d = boxMax.x - pos[i].x;
        if (d < range) force[i].x -= WALL_STIFFNESS * (range - d) + WALL_DAMPING * vel[i].x;
        d = pos[i].z - boxMin.z;
        if (d < range) force[i].z += WALL_STIFFNESS * (range - d) - WALL_DAMPING * vel[i].z;
        d = boxMax.z - pos[i].z;
        if (d < range) force[i].z -= WALL_STIFFNESS * (range - d) + WALL_DAMPING * vel[i].z;
    }
}

// ============================================================
// Integration
// ============================================================
void SPHSystem::Integrate() {
    #pragma omp parallel for
    for (int i = 0; i < numParticles; i++) {
        glm::vec3 acc = force[i] / density[i];
        vel[i] += acc * DT;
        pos[i] += vel[i] * DT;

        for (int axis = 0; axis < 3; axis++) {
            if (pos[i][axis] < boxMin[axis]) {
                pos[i][axis] = boxMin[axis];
                vel[i][axis] *= -0.3f;
            }
            if (pos[i][axis] > boxMax[axis]) {
                pos[i][axis] = boxMax[axis];
                vel[i][axis] *= -0.3f;
            }
        }
    }
}

// ============================================================
// Full update
// ============================================================
void SPHSystem::Update() {
    BuildGridAndReorder();
    ComputeDensityPressure();
    ComputeForces();
    ApplyBoundaryForces();
    Integrate();
}

// ============================================================
// Reset
// ============================================================
void SPHSystem::Reset(int scenario) {
    currentScenario = scenario;
    pos.clear(); vel.clear(); force.clear();
    density.clear(); pressure.clear();
    numParticles = 0;

    // Reset H to base before adapting
    H = 0.16f;
    PrecomputeKernels();

    // Set box size per scenario
    if (scenario == 2) {
        boxMin = glm::vec3(-2.0f, 0.0f, -2.0f);
        boxMax = glm::vec3(2.0f, 4.0f, 2.0f);
    } else {
        boxMin = glm::vec3(-1.0f, 0.0f, -1.0f);
        boxMax = glm::vec3(1.0f, 3.0f, 1.0f);
    }
    InitGrid();

    // Rebuild box wireframe
    if (boxVAO) {
        float bx0=boxMin.x, by0=boxMin.y, bz0=boxMin.z;
        float bx1=boxMax.x, by1=boxMax.y, bz1=boxMax.z;
        float boxVerts[] = {
            bx0,by0,bz0, bx1,by0,bz0,  bx1,by0,bz0, bx1,by0,bz1,
            bx1,by0,bz1, bx0,by0,bz1,  bx0,by0,bz1, bx0,by0,bz0,
            bx0,by1,bz0, bx1,by1,bz0,  bx1,by1,bz0, bx1,by1,bz1,
            bx1,by1,bz1, bx0,by1,bz1,  bx0,by1,bz1, bx0,by1,bz0,
            bx0,by0,bz0, bx0,by1,bz0,  bx1,by0,bz0, bx1,by1,bz0,
            bx1,by0,bz1, bx1,by1,bz1,  bx0,by0,bz1, bx0,by1,bz1,
        };
        glBindBuffer(GL_ARRAY_BUFFER, boxVBO);
        glBufferData(GL_ARRAY_BUFFER, sizeof(boxVerts), boxVerts, GL_STATIC_DRAW);
    }

    switch (scenario) {
        case 1: InitBlobDrop(); break;
        case 2: InitDamBreak(); break;
        case 3: InitDoubleBlob(); break;
        default: InitBlobDrop(); break;
    }

    // Resize force/density/pressure arrays
    force.resize(numParticles, glm::vec3(0.0f));
    density.resize(numParticles, 0.0f);
    pressure.resize(numParticles, 0.0f);

    // Auto-adapt H: ensure each particle has enough neighbors
    // Estimate actual spacing from number of particles and init volume
    if (numParticles > 1) {
        // Find bounding box of placed particles
        glm::vec3 pMin = pos[0], pMax = pos[0];
        for (int i = 1; i < numParticles; i++) {
            pMin = glm::min(pMin, pos[i]);
            pMax = glm::max(pMax, pos[i]);
        }
        glm::vec3 span = pMax - pMin;
        float volume = std::max(span.x, 0.01f) * std::max(span.y, 0.01f) * std::max(span.z, 0.01f);
        float spacing = cbrtf(volume / (float)numParticles);

        // H should be ~2.5× spacing for ~30 neighbors in 3D
        float desiredH = spacing * 2.5f;
        if (desiredH > H) {
            H = desiredH;
            PrecomputeKernels();
            InitGrid();
            // Rebuild box wireframe since grid changed
            if (boxVAO) {
                float bx0=boxMin.x, by0=boxMin.y, bz0=boxMin.z;
                float bx1=boxMax.x, by1=boxMax.y, bz1=boxMax.z;
                float bverts[] = {
                    bx0,by0,bz0, bx1,by0,bz0,  bx1,by0,bz0, bx1,by0,bz1,
                    bx1,by0,bz1, bx0,by0,bz1,  bx0,by0,bz1, bx0,by0,bz0,
                    bx0,by1,bz0, bx1,by1,bz0,  bx1,by1,bz0, bx1,by1,bz1,
                    bx1,by1,bz1, bx0,by1,bz1,  bx0,by1,bz1, bx0,by1,bz0,
                    bx0,by0,bz0, bx0,by1,bz0,  bx1,by0,bz0, bx1,by1,bz0,
                    bx1,by0,bz1, bx1,by1,bz1,  bx0,by0,bz1, bx0,by1,bz1,
                };
                glBindBuffer(GL_ARRAY_BUFFER, boxVBO);
                glBufferData(GL_ARRAY_BUFFER, sizeof(bverts), bverts, GL_STATIC_DRAW);
            }
            std::cout << "  Adapted H to " << H << " (spacing=" << spacing << ")" << std::endl;
        }
    }

    // Two-pass MASS calibration
    float TARGET_REST_DENSITY = 20.0f;
    if (numParticles > 0) {
        MASS = 1.0f;
        BuildGridAndReorder();
        float maxKernelSum = 0.0f;
        int sampleCount = std::min(numParticles, 20);
        int step = std::max(1, numParticles / sampleCount);
        for (int i = 0; i < numParticles; i += step) {
            float kernelSum = POLY6_COEFF * H2 * H2 * H2;
            int cx, cy, cz;
            GetCellCoords(pos[i], cx, cy, cz);
            for (int ddz = -1; ddz <= 1; ddz++) {
                int nz = cz + ddz; if (nz < 0 || nz >= gridDimZ) continue;
                for (int ddy = -1; ddy <= 1; ddy++) {
                    int ny = cy + ddy; if (ny < 0 || ny >= gridDimY) continue;
                    for (int ddx = -1; ddx <= 1; ddx++) {
                        int nx = cx + ddx; if (nx < 0 || nx >= gridDimX) continue;
                        int cell = CellIndex(nx, ny, nz);
                        for (int k = cellStart[cell]; k < cellEnd[cell]; k++) {
                            if (k == i) continue;
                            glm::vec3 rij = pos[i] - pos[k];
                            float r2 = glm::dot(rij, rij);
                            if (r2 < H2) {
                                float diff = H2 - r2;
                                kernelSum += POLY6_COEFF * diff * diff * diff;
                            }
                        }
                    }
                }
            }
            if (kernelSum > maxKernelSum) maxKernelSum = kernelSum;
        }
        MASS = TARGET_REST_DENSITY / maxKernelSum;
        REST_DENSITY = TARGET_REST_DENSITY;
    }

    std::cout << "SPH Reset: Scenario " << scenario
              << " with " << numParticles << " particles"
              << ", mass=" << MASS
              << ", rest_density=" << REST_DENSITY << std::endl;
}

// ============================================================
// Init Scenarios
// ============================================================
void SPHSystem::InitBlobDrop() {
    float sizeX = 0.8f, sizeY = 0.8f, sizeZ = 0.8f;
    float startY = 1.5f;
    int perAxis = std::max(1, (int)roundf(cbrtf((float)targetParticleCount)));
    float dx = sizeX / (float)perAxis;
    float dy = sizeY / (float)perAxis;
    float dz = sizeZ / (float)perAxis;

    for (int ix = 0; ix < perAxis; ix++)
        for (int iy = 0; iy < perAxis; iy++)
            for (int iz = 0; iz < perAxis; iz++)
                AddParticle(
                    glm::vec3(-0.4f + (ix+0.5f)*dx, startY + (iy+0.5f)*dy, -0.4f + (iz+0.5f)*dz),
                    glm::vec3(0.0f)
                );
}

void SPHSystem::InitDamBreak() {
    float sizeX = 0.8f, sizeY = 1.5f;
    float sizeZ = (boxMax.z - boxMin.z) - 0.2f;
    float startY = 1.5f;
    float volume = sizeX * sizeY * sizeZ;
    float spacing = cbrtf(volume / (float)targetParticleCount);
    int nx = std::max(1, (int)roundf(sizeX / spacing));
    int ny = std::max(1, (int)roundf(sizeY / spacing));
    int nz = std::max(1, (int)roundf(sizeZ / spacing));
    float dx = sizeX / (float)nx;
    float dy = sizeY / (float)ny;
    float dz = sizeZ / (float)nz;

    for (int ix = 0; ix < nx; ix++)
        for (int iy = 0; iy < ny; iy++)
            for (int iz = 0; iz < nz; iz++)
                AddParticle(
                    glm::vec3(boxMin.x+0.1f+(ix+0.5f)*dx, startY+(iy+0.5f)*dy, boxMin.z+0.1f+(iz+0.5f)*dz),
                    glm::vec3(0.0f)
                );
}

void SPHSystem::InitDoubleBlob() {
    float blobSize = 0.5f;
    float startY = 1.2f;
    int halfCount = targetParticleCount / 2;
    int perAxis = std::max(1, (int)roundf(cbrtf((float)halfCount)));
    float d = blobSize / (float)perAxis;

    for (int ix = 0; ix < perAxis; ix++)
        for (int iy = 0; iy < perAxis; iy++)
            for (int iz = 0; iz < perAxis; iz++) {
                AddParticle(
                    glm::vec3(-0.7f+(ix+0.5f)*d, startY+(iy+0.5f)*d, -0.25f+(iz+0.5f)*d),
                    glm::vec3(2.0f, 0.0f, 0.0f)
                );
                AddParticle(
                    glm::vec3(0.2f+(ix+0.5f)*d, startY+(iy+0.5f)*d, -0.25f+(iz+0.5f)*d),
                    glm::vec3(-2.0f, 0.0f, 0.0f)
                );
            }
}

// ============================================================
// OpenGL
// ============================================================
void SPHSystem::InitGL() {
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, 0, nullptr, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), (void*)0);
    glEnableVertexAttribArray(0);
    glBindVertexArray(0);

    float bx0=boxMin.x, by0=boxMin.y, bz0=boxMin.z;
    float bx1=boxMax.x, by1=boxMax.y, bz1=boxMax.z;
    float boxVerts[] = {
        bx0,by0,bz0, bx1,by0,bz0,  bx1,by0,bz0, bx1,by0,bz1,
        bx1,by0,bz1, bx0,by0,bz1,  bx0,by0,bz1, bx0,by0,bz0,
        bx0,by1,bz0, bx1,by1,bz0,  bx1,by1,bz0, bx1,by1,bz1,
        bx1,by1,bz1, bx0,by1,bz1,  bx0,by1,bz1, bx0,by1,bz0,
        bx0,by0,bz0, bx0,by1,bz0,  bx1,by0,bz0, bx1,by1,bz0,
        bx1,by0,bz1, bx1,by1,bz1,  bx0,by0,bz1, bx0,by1,bz1,
    };
    glGenVertexArrays(1, &boxVAO);
    glGenBuffers(1, &boxVBO);
    glBindVertexArray(boxVAO);
    glBindBuffer(GL_ARRAY_BUFFER, boxVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(boxVerts), boxVerts, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3*sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glBindVertexArray(0);
}

void SPHSystem::Draw(unsigned int shaderProgram) {
    if (numParticles == 0) return;

    // Upload pos array directly (glm::vec3 is tightly packed)
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, numParticles * sizeof(glm::vec3),
                 pos.data(), GL_DYNAMIC_DRAW);
    glDrawArrays(GL_POINTS, 0, numParticles);
    glBindVertexArray(0);
}

void SPHSystem::DrawBox(unsigned int shaderProgram) {
    glBindVertexArray(boxVAO);
    glDrawArrays(GL_LINES, 0, 24);
    glBindVertexArray(0);
}
