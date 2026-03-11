cmake_minimum_required(VERSION 3.15)

project(SPHSimulation C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable optimizations even in Debug for MSVC (SPH inner loops need it)
if(MSVC)
    # RelWithDebInfo-like flags for Debug: optimize but keep debug info
    set(CMAKE_C_FLAGS_DEBUG "/O2 /Ob2 /DNDEBUG /Zi /fp:fast /openmp")
    set(CMAKE_CXX_FLAGS_DEBUG "/O2 /Ob2 /DNDEBUG /Zi /fp:fast /openmp")
    set(CMAKE_C_FLAGS_RELEASE "/O2 /Ob2 /DNDEBUG /fp:fast /openmp")
    set(CMAKE_CXX_FLAGS_RELEASE "/O2 /Ob2 /DNDEBUG /fp:fast /openmp")
endif()

# Include directories
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# Find OpenGL
find_package(OpenGL REQUIRED)

# Find OpenMP for parallel SPH
find_package(OpenMP)

# Source files
set(SOURCES
    src/main.cpp
    src/SPHSystem.cpp
    src/glad.c
    src/imgui.cpp
    src/imgui_demo.cpp
    src/imgui_draw.cpp
    src/imgui_tables.cpp
    src/imgui_widgets.cpp
    src/imgui_impl_glfw.cpp
    src/imgui_impl_opengl3.cpp
)

# Create executable
add_executable(${PROJECT_NAME} ${SOURCES})

# Link directories
target_link_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/libs)

# Link libraries
if(WIN32)
    target_link_libraries(${PROJECT_NAME} PRIVATE glfw3 ${OPENGL_LIBRARIES})
else()
    target_link_libraries(${PROJECT_NAME} PRIVATE glfw ${OPENGL_LIBRARIES})
endif()

if(OpenMP_CXX_FOUND)
    target_link_libraries(${PROJECT_NAME} PRIVATE OpenMP::OpenMP_CXX)
endif()
