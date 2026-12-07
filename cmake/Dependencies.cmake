# All third-party dependencies are declared here.

# --- GLM (vendored in vendor/glm) → target glm::glm ---
# Header-only: don't compile GLM as a library, don't build its tests.
set(GLM_BUILD_LIBRARY OFF CACHE BOOL "" FORCE)
set(GLM_BUILD_TESTS   OFF CACHE BOOL "" FORCE)
add_subdirectory(${PROJECT_SOURCE_DIR}/vendor/glm ${CMAKE_BINARY_DIR}/vendor/glm EXCLUDE_FROM_ALL)

# --- raylib (vendored in vendor/raylib, tag 6.2) → target raylib ---
# Static library on the desktop GLFW backend; examples and games are not vendored.
set(BUILD_SHARED_LIBS OFF     CACHE BOOL   "" FORCE)
set(BUILD_EXAMPLES    OFF     CACHE BOOL   "" FORCE)
set(PLATFORM          Desktop CACHE STRING "" FORCE)
add_subdirectory(${PROJECT_SOURCE_DIR}/vendor/raylib ${CMAKE_BINARY_DIR}/vendor/raylib EXCLUDE_FROM_ALL)

# --- Dear ImGui (vendored in vendor/imgui, tag v1.93.1) → target imgui::imgui ---
# Built by hand: ImGui ships no CMake. Core sources only, no platform/renderer backend.
add_library(imgui STATIC
    ${PROJECT_SOURCE_DIR}/vendor/imgui/imgui.cpp
    ${PROJECT_SOURCE_DIR}/vendor/imgui/imgui_demo.cpp
    ${PROJECT_SOURCE_DIR}/vendor/imgui/imgui_draw.cpp
    ${PROJECT_SOURCE_DIR}/vendor/imgui/imgui_tables.cpp
    ${PROJECT_SOURCE_DIR}/vendor/imgui/imgui_widgets.cpp
)
add_library(imgui::imgui ALIAS imgui)
target_include_directories(imgui PUBLIC ${PROJECT_SOURCE_DIR}/vendor/imgui)
