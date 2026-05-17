# SPH Fluid Simulator

A real-time 3D fluid simulation built in C++17 with OpenGL 3.3. It implements **Smoothed Particle Hydrodynamics (SPH)** — a particle-based method for simulating fluids — with a focus on physical accuracy and interactive performance.

## Demo

![SPH Simulation Demo](Demo/demo_sim_vid.gif)

---

## Features

- **Three simulation scenarios** — Blob Drop, Dam Break, and Double Blob Collision
- **Real-time interactive UI** via Dear ImGui — tune physics parameters (stiffness, viscosity, gravity, timestep) live
- **High-performance SPH engine** with several key optimizations:
  - Flat-grid spatial hashing reduces neighbor search from O(N²) to O(N×k)
  - Structure-of-Arrays (SoA) particle layout for cache efficiency
  - Memory reordering so particles in the same cell are contiguous in RAM
  - OpenMP multithreading across all major physics passes
  - Precomputed kernel coefficients (Poly6, Spiky, Viscosity Laplacian)
- **Auto-calibration** — smoothing radius `h` and particle mass self-tune to the chosen particle count so rest density stays stable
- **Sphere-shaded particles** rendered as GL_POINTS with a GLSL fragment shader impostor

---

## Physics Overview

Each simulation step runs five stages:

1. **Build Grid & Reorder** — assign particles to a uniform spatial grid and physically reorder them in memory for locality
2. **Compute Density & Pressure** — Poly6 kernel density estimate; pressure from Tait equation of state
3. **Compute Forces** — Spiky-kernel pressure force + viscosity Laplacian force + gravity
4. **Apply Boundary Forces** — spring-damper repulsion from all six box walls
5. **Integrate** — semi-implicit Euler (velocity updated before position for stability)

Reference papers included in the repo:
- Müller et al., *Particle-Based Fluid Simulation for Interactive Applications* (EG 2014 SPH STAR)
- Bauer et al., *SPH Survey* (CGF 2022)

---

## Controls

| Input | Action |
|---|---|
| `W A S D` | Move camera |
| `Q / E` | Move camera up / down |
| Right-click + drag | Look around |
| Scroll wheel | Zoom (FOV) |
| `1` | Scenario: Blob Drop |
| `2` | Scenario: Dam Break |
| `3` | Scenario: Double Blob Collision |
| `Space` | Pause / resume simulation |
| `R` | Reset current scenario |

---

## Requirements

- **Windows** (pre-built `glfw3.lib` is included for MSVC)
- **CMake** 3.15+
- **Visual Studio 2019+** or any MSVC-compatible compiler with C++17 support
- **OpenMP** (included with MSVC)
- GPU with OpenGL 3.3 Core Profile support

> GLM, GLAD, Dear ImGui, and GLFW headers are all bundled in the repo — no package manager needed.

---

## Build & Run

```powershell
# 1. Clone the repo
git clone <repo-url>
cd SPH-Simulator

# 2. Configure with CMake (Visual Studio generator)
cmake -B build -G "Visual Studio 17 2022" -A x64

# 3. Build in Release mode
cmake --build build --config Release

# 4. Run
./build/Release/SPHSimulation.exe
```

> For Visual Studio 2019, replace `"Visual Studio 17 2022"` with `"Visual Studio 16 2019"`.

The executable looks for the `Shader/` directory relative to the working directory, so run it from the repo root or copy the `Shader/` folder next to the binary.

---

## Project Structure

```
SPH-Simulator/
├── src/
│   ├── main.cpp          # Window, render loop, ImGui UI, input handling
│   ├── SPHSystem.cpp     # Core SPH physics engine
│   └── glad.c            # OpenGL function loader
├── include/
│   ├── SPHSystem.h       # SPH class definition and particle data
│   ├── Camera.h          # FPS camera (header-only)
│   ├── Shader.h          # GLSL shader loader (header-only)
│   ├── glm/              # GLM math library (header-only)
│   ├── imgui/            # Dear ImGui headers
│   └── glad/             # GLAD OpenGL headers
├── Shader/
│   ├── particle.vert/frag  # Sphere-impostor particle rendering
│   └── ground.vert/frag    # Phong-lit ground plane and bounding box
├── libs/
│   └── glfw3.lib         # Pre-built GLFW3 (Windows/MSVC)
├── Demo/
│   └── demo_sim_vid.gif  # Recorded simulation demo
├── CMakeLists.txt
└── README.md
```

---

## Acknowledgements

- [GLFW](https://www.glfw.org/) — windowing and input
- [GLAD](https://glad.dav1d.de/) — OpenGL loader
- [GLM](https://github.com/g-truc/glm) — math library
- [Dear ImGui](https://github.com/ocornut/imgui) — immediate-mode GUI
