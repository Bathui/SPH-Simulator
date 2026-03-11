#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "Shader.h"
#include "Camera.h"
#include "SPHSystem.h"

// ImGui Headers
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <iostream>
#include <chrono>

#ifdef _OPENMP
#include <omp.h>
#endif

// ============================================================
// Globals
// ============================================================
Camera camera(glm::vec3(0.0f, 3.0f, 7.0f));
float lastX = 640, lastY = 360;
bool firstMouse = true;
float deltaTime = 0.0f;
float lastFrame = 0.0f;

bool paused = false;
bool spaceWasPressed = false;
bool key1WasPressed = false;
bool key2WasPressed = false;
bool key3WasPressed = false;
bool keyRWasPressed = false;

// Fixed timestep accumulator
float physicsAccumulator = 0.0f;

// ============================================================
// Callbacks
// ============================================================
void framebuffer_size_callback(GLFWwindow* window, int width, int height) {
    glViewport(0, 0, width, height);
}

void mouse_callback(GLFWwindow* window, double xposIn, double yposIn) {
    // Only rotate when right mouse button is held
    if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) != GLFW_PRESS) {
        firstMouse = true;
        return;
    }

    float xpos = static_cast<float>(xposIn);
    float ypos = static_cast<float>(yposIn);

    if (firstMouse) {
        lastX = xpos;
        lastY = ypos;
        firstMouse = false;
    }

    float xoffset = xpos - lastX;
    float yoffset = lastY - ypos;
    lastX = xpos;
    lastY = ypos;

    camera.ProcessMouseMovement(xoffset, yoffset);
}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset) {
    camera.Zoom -= (float)yoffset * 2.0f;
    if (camera.Zoom < 5.0f) camera.Zoom = 5.0f;
    if (camera.Zoom > 90.0f) camera.Zoom = 90.0f;
}

// ============================================================
// Input Processing
// ============================================================
void processInput(GLFWwindow* window, SPHSystem& sph) {
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    // Camera movement
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) camera.ProcessKeyboard(0, deltaTime);
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) camera.ProcessKeyboard(1, deltaTime);
    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) camera.ProcessKeyboard(2, deltaTime);
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) camera.ProcessKeyboard(3, deltaTime);
    if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS) camera.ProcessKeyboard(4, deltaTime);
    if (glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS) camera.ProcessKeyboard(5, deltaTime);

    // Scenario selection (1, 2, 3) — one-shot
    bool key1Down = glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS;
    if (key1Down && !key1WasPressed) sph.Reset(1);
    key1WasPressed = key1Down;

    bool key2Down = glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS;
    if (key2Down && !key2WasPressed) sph.Reset(2);
    key2WasPressed = key2Down;

    bool key3Down = glfwGetKey(window, GLFW_KEY_3) == GLFW_PRESS;
    if (key3Down && !key3WasPressed) sph.Reset(3);
    key3WasPressed = key3Down;

    // Reset current scenario — one-shot
    bool keyRDown = glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS;
    if (keyRDown && !keyRWasPressed) sph.Reset(sph.currentScenario);
    keyRWasPressed = keyRDown;

    // Pause toggle — one-shot
    bool spaceDown = glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS;
    if (spaceDown && !spaceWasPressed) {
        paused = !paused;
    }
    spaceWasPressed = spaceDown;
}

// ============================================================
// Main
// ============================================================
int main() {
    // --- GLFW Init ---
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1280, 720, "SPH Fluid Simulation", NULL, NULL);
    if (!window) {
        std::cout << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
    glfwSetCursorPosCallback(window, mouse_callback);
    glfwSetScrollCallback(window, scroll_callback);

    // --- GLAD Init ---
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::cout << "Failed to initialize GLAD" << std::endl;
        return -1;
    }

    // --- OpenGL State ---
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // --- ImGui Init ---
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    // --- Load Shaders ---
    Shader particleShader("Shader/particle.vert", "Shader/particle.frag");
    Shader groundShader("Shader/ground.vert", "Shader/ground.frag");

    // --- Create SPH System ---
    SPHSystem sph;

    // --- Ground Plane Geometry ---
    float groundVertices[] = {
        // Positions               // Normals
        -10.0f, 0.0f, -10.0f,       0.0f, 1.0f, 0.0f,
         10.0f, 0.0f, -10.0f,       0.0f, 1.0f, 0.0f,
         10.0f, 0.0f,  10.0f,       0.0f, 1.0f, 0.0f,
         10.0f, 0.0f,  10.0f,       0.0f, 1.0f, 0.0f,
        -10.0f, 0.0f,  10.0f,       0.0f, 1.0f, 0.0f,
        -10.0f, 0.0f, -10.0f,       0.0f, 1.0f, 0.0f,
    };
    unsigned int groundVAO, groundVBO;
    glGenVertexArrays(1, &groundVAO);
    glGenBuffers(1, &groundVBO);
    glBindVertexArray(groundVAO);
    glBindBuffer(GL_ARRAY_BUFFER, groundVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(groundVertices), groundVertices, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);

    // --- Simulation substep count ---
    int subSteps = 4;
    float pointSize = 1.0f;
    glm::vec3 particleColor(0.2f, 0.5f, 0.9f); // Water blue

    // ============================================================
    // Main Render Loop
    // ============================================================
    while (!glfwWindowShouldClose(window)) {
        float currentFrame = (float)glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;
        if (deltaTime > 0.033f) deltaTime = 0.033f; // Cap to ~30 FPS

        processInput(window, sph);

        // --- ImGui Frame ---
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // --- ImGui Controls ---
        ImGui::Begin("SPH Controls");
        ImGui::Text("Particles: %d", sph.numParticles);
        ImGui::Text("FPS: %.1f", 1.0f / deltaTime);
#ifdef _OPENMP
        ImGui::Text("OpenMP Threads: %d", omp_get_max_threads());
#endif
        ImGui::Separator();

        ImGui::Text("Scenarios (Press Key):");
        ImGui::Text("  [1] Blob Drop");
        ImGui::Text("  [2] Dam Break");
        ImGui::Text("  [3] Double Blob Collision");
        ImGui::Text("  [R] Reset  [Space] Pause");
        ImGui::Separator();

        if (ImGui::Button(paused ? "Resume (Space)" : "Pause (Space)")) {
            paused = !paused;
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset (R)")) {
            sph.Reset(sph.currentScenario);
        }

        ImGui::Separator();
        ImGui::Text("Particle Count");
        ImGui::InputInt("Target Count", &sph.targetParticleCount, 100, 500);
        if (sph.targetParticleCount < 8) sph.targetParticleCount = 8;
        if (ImGui::Button("Apply & Reset")) {
            sph.Reset(sph.currentScenario);
        }

        ImGui::Separator();
        ImGui::Text("Physics Parameters");
        ImGui::SliderFloat("Gas Stiffness (k)", &sph.GAS_CONST, 500.0f, 10000.0f);
        ImGui::SliderFloat("Viscosity (mu)", &sph.VISCOSITY, 0.5f, 15.0f);
        ImGui::SliderFloat("Rest Density", &sph.REST_DENSITY, 1.0f, 200.0f);
        ImGui::SliderFloat("Gravity Y", &sph.GRAVITY.y, -20.0f, 0.0f);
        ImGui::SliderFloat("Time Step", &sph.DT, 0.0001f, 0.003f, "%.5f");
        ImGui::SliderInt("Sub-Steps", &subSteps, 1, 10);

        ImGui::Separator();
        ImGui::Text("Rendering");
        ImGui::SliderFloat("Point Size", &pointSize, 0.1f, 4.0f);
        ImGui::ColorEdit3("Particle Color", &particleColor.x);

        ImGui::Separator();
        ImGui::Text("Boundary");
        ImGui::SliderFloat("Wall Stiffness", &sph.WALL_STIFFNESS, 1000.0f, 50000.0f);
        ImGui::SliderFloat("Wall Damping", &sph.WALL_DAMPING, 10.0f, 200.0f);

        ImGui::Separator();
        ImGui::Text("Camera: WASD + Right-Click");
        ImGui::Text("  Q/E = Up/Down, Scroll = Zoom");
        ImGui::End();

        // --- Physics Update (adaptive: limit total physics time per frame) ---
        if (!paused) {
            physicsAccumulator += deltaTime;
            // Cap accumulator to max 4 steps worth
            float maxAccum = sph.DT * 4.0f;
            if (physicsAccumulator > maxAccum) physicsAccumulator = maxAccum;

            // Measure physics time and stop if exceeding frame budget
            auto physStart = std::chrono::high_resolution_clock::now();
            while (physicsAccumulator >= sph.DT) {
                sph.Update();
                physicsAccumulator -= sph.DT;

                // Check if we've used more than 25ms on physics (leave time for rendering)
                auto elapsed = std::chrono::high_resolution_clock::now() - physStart;
                if (std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count() > 25) {
                    physicsAccumulator = 0.0f; // drop remaining time
                    break;
                }
            }
        }

        // --- Render ---
        glClearColor(0.15f, 0.15f, 0.2f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        int windowW, windowH;
        glfwGetWindowSize(window, &windowW, &windowH);
        float aspect = (float)windowW / (float)windowH;

        glm::mat4 projection = glm::perspective(glm::radians(camera.Zoom), aspect, 0.1f, 100.0f);
        glm::mat4 view = camera.GetViewMatrix();
        glm::mat4 model = glm::mat4(1.0f);

        // 1. Draw ground plane
        groundShader.use();
        groundShader.setMat4("projection", projection);
        groundShader.setMat4("view", view);
        groundShader.setMat4("model", model);
        groundShader.setVec3("lightDir", glm::vec3(-0.5f, -1.0f, -0.5f));
        groundShader.setVec3("viewPos", camera.Position);
        groundShader.setVec3("objectColor", glm::vec3(0.55f, 0.55f, 0.5f));
        glBindVertexArray(groundVAO);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        glBindVertexArray(0);

        // 2. Draw bounding box wireframe
        groundShader.setVec3("objectColor", glm::vec3(0.8f, 0.8f, 0.8f));
        sph.DrawBox(groundShader.ID);

        // 3. Draw particles
        particleShader.use();
        particleShader.setMat4("projection", projection);
        particleShader.setMat4("view", view);
        particleShader.setMat4("model", model);
        particleShader.setFloat("pointSize", pointSize);
        particleShader.setVec3("particleColor", particleColor);
        particleShader.setVec3("lightDir", glm::vec3(-0.5f, -1.0f, -0.5f));
        sph.Draw(particleShader.ID);

        // 4. Render ImGui
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    // --- Cleanup ---
    glDeleteVertexArrays(1, &groundVAO);
    glDeleteBuffers(1, &groundVBO);

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwTerminate();
    return 0;
}
