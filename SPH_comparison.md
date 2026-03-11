# SPH Methods Comparison — Our Implementation vs. Paper Formulations

This document compares the derivative computation methods described in the reference papers (2014 EG SPH STAR / 2022 CGF SPH Survey) with our implementation.

---

## Summary

| Aspect | Paper Formulation | Our Implementation |
|---|---|---|
| **Gradient** | Symmetric: ρ_i Σ m_j (A_i/ρ_i² + A_j/ρ_j²) ∇W | Average pressure: Σ m_j (p_i+p_j)/(2ρ_j) ∇W_spiky |
| **Laplacian** | Brookshaw: 2 Σ (m_j/ρ_j) A_ij (x·∇W)/(x·x+0.01h²) | Dedicated viscosity kernel: μ Σ (m_j/ρ_j)(v_j-v_i) ∇²W_visc |
| **Kernels** | Generic W with gradient via (1/h^(d+1)) df/dq | Three specialized kernels (Poly6, Spiky, Viscosity) |
| **Integration** | Forward Euler mentioned | Semi-implicit Euler |

---

## 1. Pressure Force (Gradient Computation)

### Paper's Symmetric Gradient

The paper uses a **symmetric SPH gradient** that conserves momentum exactly:

```
∇A_i = ρ_i × Σ_j m_j × (A_i/ρ_i² + A_j/ρ_j²) × ∇W_ij
```

Applied to pressure, this becomes:

```
F_pressure_i = -ρ_i × Σ_j m_j × (p_i/ρ_i² + p_j/ρ_j²) × ∇W_ij
```

> This formulation ensures **Newton's 3rd law** is satisfied exactly: `F_ij = -F_ji`. It comes from rewriting the pressure gradient using the identity `∇(p/ρ) = ∇p/ρ - p∇ρ/ρ²`.

### Our Implementation

We use an **average pressure** formulation:

```
F_pressure_i = -Σ_j m_j × (p_i + p_j) / (2 × ρ_j) × ∇W_spiky
```

### Difference

| | Paper | Ours |
|---|---|---|
| Symmetry | Exact momentum conservation via (p_i/ρ_i² + p_j/ρ_j²) | Approximate via (p_i + p_j)/2 |
| Kernel | Generic ∇W (any kernel) | Spiky gradient kernel specifically |
| Behavior | More physically accurate pairing | Simpler, works well in practice |

**In practice:** Both produce visually similar results. The paper's form is preferred for accuracy-critical simulations; ours is the standard real-time approach from Müller 2003.

---

## 2. Viscosity Force (Laplacian Computation)

### Paper's Brookshaw Laplacian

The paper uses a **finite-difference-style Laplacian** (Brookshaw 2003):

```
∇²A_i = 2 × Σ_j (m_j / ρ_j) × A_ij × (x_ij · ∇W_ij) / (x_ij · x_ij + 0.01h²)
```

where:
- `A_ij = A_i - A_j` (the difference in quantity between particles)
- `x_ij = x_i - x_j` (position difference)
- `0.01h²` prevents division by zero when particles are very close

> This formulation approximates the Laplacian using the **Taylor expansion** of the field around each particle. It works with **any** kernel function and is more general-purpose.

### Our Implementation

We use a **dedicated viscosity Laplacian kernel** (Müller 2003):

```
F_visc_i = μ × Σ_j (m_j / ρ_j) × (v_j - v_i) × ∇²W_visc

where:  ∇²W_visc(r, h) = (45 / πh⁶) × (h - r)
```

### Difference

| | Paper (Brookshaw) | Ours (Müller) |
|---|---|---|
| Kernel | Any kernel, uses ∇W | Dedicated ∇²W_visc kernel |
| Formula | Projects difference along position vector | Direct Laplacian evaluation |
| Stability | Always positive (guaranteed damping) | Also always positive (by kernel choice) |
| Generality | Works for any scalar/vector Laplacian | Only works for viscosity |

**Key insight:** Both ensure the Laplacian is always positive (critical for stability — negative Laplacian would accelerate particles instead of damping them). The paper's Brookshaw method achieves this through the dot product structure; ours achieves it by choosing a kernel whose Laplacian is inherently non-negative.

---

## 3. Kernel Gradient Computation

### Paper's Approach

The paper describes a general method for computing ∇W:

```
|∇W_ij| = dW/dx = (dW/dq)(dq/dx) = (1/h^(d+1)) × df/dq
```

where `q = r/h` is the normalized distance and `d` is the spatial dimension (3 for 3D). The gradient direction is the unit vector `r̂_ij`.

> This is a **general framework** — you pick any kernel function f(q) and apply this formula to get its gradient.

### Our Implementation

We use **pre-derived analytical gradients** for each specific kernel:

```
Spiky gradient: ∇W_spiky = -(45/πh⁶)(h-r)² × r̂
```

The coefficient is precomputed once:

```cpp
SPIKY_GRAD_COEFF = -45.0f / (PI * h6);  // computed in PrecomputeKernels()
```

### Difference

The paper gives a **general recipe**; we apply it to a **specific kernel**. The results are mathematically equivalent — our Spiky gradient is what you get when you apply the paper's formula to the Spiky kernel function.

---

## 4. Equations of Motion

### Paper's Navier-Stokes

```
dv_i/dt = μ∇²v_i - (1/ρ_i)∇p_i + f_i/m_i
```

Three terms:
1. `μ∇²v` — viscosity (smooths velocity)
2. `-(1/ρ)∇p` — pressure (pushes from high to low pressure)
3. `f/m` — external forces (gravity)

### Our Implementation

We compute the same three terms but accumulate them differently:

```cpp
// In ComputeForces():
force[i] = F_pressure + F_viscosity + density[i] * GRAVITY;

// In Integrate():
acceleration = force[i] / density[i];   // = F/ρ (per unit volume → per unit mass)
vel[i] += acceleration * DT;
```

### Difference

| | Paper | Ours |
|---|---|---|
| Integration | Forward Euler: v += a×dt, x += v_old×dt | **Semi-implicit Euler**: v += a×dt, x += v_new×dt |

We use **semi-implicit Euler** (also called symplectic Euler) which is more stable because the position update uses the already-updated velocity. The paper mentions standard forward Euler, but semi-implicit is strictly better for the same computational cost.

---

## 5. What We Could Adopt from the Papers

If we wanted to more closely match the papers, we would change:

1. **Pressure gradient** → Use `ρ_i(p_i/ρ_i² + p_j/ρ_j²)` instead of `(p_i+p_j)/(2ρ_j)` for exact momentum conservation
2. **Viscosity Laplacian** → Use the Brookshaw formulation for a more general and potentially more accurate Laplacian
3. **Single kernel** → Use one kernel (like cubic spline) for everything instead of three specialized kernels

These changes would improve physical accuracy at the cost of some simplicity.
