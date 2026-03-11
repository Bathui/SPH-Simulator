# SPH Fluid Simulation — Mechanisms & Implementation

This document explains the physics mechanisms behind `SPHSystem.cpp` and how each is implemented in code.

---

## 1. SPH Overview

**Smoothed Particle Hydrodynamics (SPH)** represents a fluid as a collection of discrete particles. Each particle carries physical properties (mass, velocity, density, pressure) and interacts with nearby particles through **kernel functions** — smooth, radially symmetric weighting functions that approximate continuous fluid behavior.

The fundamental SPH interpolation rule:

$$A(\mathbf{r}) = \sum_j m_j \frac{A_j}{\rho_j} W(\mathbf{r} - \mathbf{r}_j, h)$$

where $A$ is any field quantity, $m_j$ is neighbor mass, $\rho_j$ is neighbor density, and $W$ is the smoothing kernel with radius $h$.

---

## 2. Smoothing Kernels

Three different kernels are used for different physical quantities, each chosen for mathematical properties that ensure stability.

### 2.1 Poly6 Kernel — Density Computation

```
W_poly6(r, h) = (315 / 64πh⁹) × (h² - r²)³    for 0 ≤ r ≤ h
```

**Why Poly6?** It's smooth everywhere (no discontinuities in derivatives) and only depends on `r²`, so we never need `sqrt()` — just `dot(rij, rij)`.

**Implementation** ([SPHSystem.cpp](file:///e:/computer%20science/school%20course/cse%20169/SPH_simulator/src/SPHSystem.cpp#L159-L178)):
```cpp
// Precomputed coefficient (once in PrecomputeKernels)
POLY6_COEFF = 315.0f / (64.0f * PI * h9);

// In ComputeDensityPressure — inner loop:
float r2 = rx*rx + ry*ry + rz*rz;   // no sqrt needed!
if (r2 < H2) {
    float diff = H2 - r2;            // (h² - r²)
    d += MASS * POLY6_COEFF * diff * diff * diff;  // × (h² - r²)³
}
```

### 2.2 Spiky Gradient Kernel — Pressure Force

```
∇W_spiky(r, h) = -(45 / πh⁶) × (h - r)² × (r̂)    for 0 ≤ r ≤ h
```

**Why Spiky?** The Poly6 gradient goes to zero at `r=0`, which would cause particles at the same position to feel no pressure repulsion. The Spiky kernel's gradient is maximally repulsive at `r=0`, preventing particle clumping.

**Implementation** ([SPHSystem.cpp](file:///e:/computer%20science/school%20course/cse%20169/SPH_simulator/src/SPHSystem.cpp#L204-L215)):
```cpp
float r = sqrtf(r2);          // need actual distance for direction
float diff = H - r;           // (h - r)
float pAvg = (pi_press + pressure[j]) * 0.5f;
float pCoeff = -MASS * pAvg * invDensJ * SPIKY_GRAD_COEFF * diff * diff;
// Apply along direction vector r̂ = rij / |rij|
fpx += dirx * pCoeff;
fpy += diry * pCoeff;
fpz += dirz * pCoeff;
```

### 2.3 Viscosity Laplacian Kernel — Viscosity Force

```
∇²W_visc(r, h) = (45 / πh⁶) × (h - r)    for 0 ≤ r ≤ h
```

**Why this kernel?** The Laplacian of most kernels can go negative near `r=0`, which would cause viscosity to accelerate particles instead of dampening them. This kernel's Laplacian is always positive.

**Implementation** ([SPHSystem.cpp](file:///e:/computer%20science/school%20course/cse%20169/SPH_simulator/src/SPHSystem.cpp#L217-L222)):
```cpp
float vCoeff = VISCOSITY * MASS * invDensJ * VISC_LAP_COEFF * diff;
fvx += vCoeff * (vel[j].x - pi_vx);  // smooths toward neighbor velocity
fvy += vCoeff * (vel[j].y - pi_vy);
fvz += vCoeff * (vel[j].z - pi_vz);
```

---

## 3. Physics Pipeline

Each `Update()` call runs 5 stages in sequence:

### 3.1 BuildGridAndReorder — Spatial Hashing

**Mechanism:** Divides the simulation space into a uniform grid of cell size `H`. Each particle is assigned to a cell based on its position. Particles are then **physically reordered** in memory so that particles in the same cell are contiguous.

**Why?** Naively checking all N particles for neighbors is O(N²). The grid reduces this to O(N×k) where k≈30 is the average neighbor count.

**Implementation** ([SPHSystem.cpp](file:///e:/computer%20science/school%20course/cse%20169/SPH_simulator/src/SPHSystem.cpp#L108-L145)):
```
Step 1: Compute cell index for each particle
Step 2: Count particles per cell → cellStart[]
Step 3: Prefix sum to get cell boundaries
Step 4: Copy particles into sorted order using temp arrays
Step 5: Swap sorted arrays back into pos[], vel[]
```

Neighbor lookup is then: for each of the **27 adjacent cells** (3×3×3), iterate particles in `cellStart[cell]` to `cellEnd[cell]`.

### 3.2 ComputeDensityPressure

**Mechanism:** For each particle $i$, compute density as the weighted sum of nearby particle masses:

$$\rho_i = \sum_j m_j \cdot W_{poly6}(|\mathbf{r}_i - \mathbf{r}_j|, h)$$

Then compute pressure using the **equation of state**:

$$p_i = k \cdot (\rho_i - \rho_0)$$

where $k$ = `GAS_CONST` (stiffness) and $\rho_0$ = `REST_DENSITY`.

- Positive pressure (ρ > ρ₀) → particles push apart
- Negative pressure (ρ < ρ₀) → particles attract (clamped to avoid instability)

### 3.3 ComputeForces

Three forces act on each particle:

**Pressure force** — pushes particles from high to low pressure regions:

$$\mathbf{F}_i^{pressure} = -\sum_j m_j \frac{p_i + p_j}{2\rho_j} \nabla W_{spiky}$$

**Viscosity force** — dampens velocity differences between neighbors:

$$\mathbf{F}_i^{viscosity} = \mu \sum_j m_j \frac{\mathbf{v}_j - \mathbf{v}_i}{\rho_j} \nabla^2 W_{visc}$$

**Gravity:**

$$\mathbf{F}_i^{gravity} = \rho_i \cdot \mathbf{g}$$

### 3.4 ApplyBoundaryForces

**Mechanism:** Spring-damper penalty forces push particles away from walls:

$$F_{wall} = k_{wall} \cdot (range - d) - c_{damp} \cdot v_n$$

where `d` = distance to wall, `range` = 0.1 (fixed), and `v_n` = velocity normal to wall.

### 3.5 Integrate — Semi-Implicit Euler

```
velocity += (force / density) × dt    ← update velocity first
position += velocity × dt             ← then use NEW velocity
```

**Why semi-implicit?** Using the updated velocity for position is more stable than explicit Euler (which uses old velocity). It's also simpler than fully implicit methods.

Hard clamp safety net: if a particle escapes the box despite spring forces, clamp its position and reverse its velocity with 0.3× damping.

---

## 4. Auto-Calibration

### 4.1 Adaptive Smoothing Radius (H)

**Problem:** With few particles in a large volume, the spacing between particles may exceed H, meaning particles can't see each other at all.

**Solution:** After placing particles, compute actual spacing. If `spacing × 2.5 > H`, scale H up so each particle has ~30 neighbors.

```cpp
float spacing = cbrtf(volume / numParticles);
float desiredH = spacing * 2.5f;
if (desiredH > H) { H = desiredH; PrecomputeKernels(); InitGrid(); }
```

### 4.2 Two-Pass Mass Calibration

**Problem:** MASS determines the density scale. With different particle counts and volumes, a fixed MASS produces wildly different rest densities.

**Solution:** Two-pass calibration ensures `REST_DENSITY = 20` regardless of scenario:

1. Set `MASS = 1.0` and measure the maximum kernel sum from the initial arrangement
2. Set `MASS = 20.0 / kernelSum` so that `density = MASS × kernelSum = 20`

---

## 5. Parallelization (OpenMP)

The three hot loops are parallelized with `#pragma omp parallel for`:

| Function | Schedule | Why |
|---|---|---|
| `ComputeDensityPressure` | `dynamic, 128` | Uneven neighbor counts near boundaries |
| `ComputeForces` | `dynamic, 128` | Same reason |
| `Integrate` | `static` | Uniform work per particle |
| `ApplyBoundaryForces` | `static` | Uniform work per particle |

**Dynamic scheduling** assigns chunks of 128 particles to threads on demand, balancing work when some particles have many neighbors and others have few.

---

## 6. Data Layout — Structure of Arrays (SoA)

Instead of:
```cpp
struct Particle { vec3 pos, vel, force; float density, pressure; };
vector<Particle> particles;  // AoS - bad for cache
```

We use:
```cpp
vector<vec3> pos;       // all positions contiguous
vector<vec3> vel;       // all velocities contiguous  
vector<float> density;  // all densities contiguous
```

**Why?** The density loop only reads `pos[]`. With AoS, reading `pos[i]` also loads `vel`, `force`, `density`, `pressure` into cache lines — wasting 60% of cache bandwidth. SoA ensures the cache is filled with only the data actually needed.
