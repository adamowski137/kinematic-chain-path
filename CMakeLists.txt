cmake_minimum_required(VERSION 3.10)
project(SampleSDLProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
set(BUILD_SHARED_LIBS OFF)
# Add SDL3 as a subdirectory (submodule)
add_subdirectory(external/SDL)
add_subdirectory(external/math137)

add_library(imgui STATIC
    external/imgui/imgui.cpp
    external/imgui/imgui_draw.cpp
    external/imgui/imgui_widgets.cpp
    external/imgui/imgui_tables.cpp
    external/imgui/imgui_demo.cpp
    external/imgui/backends/imgui_impl_sdl3.cpp
    external/imgui/backends/imgui_impl_sdlrenderer3.cpp
)

target_include_directories(imgui PUBLIC 
  external/imgui 
  external/imgui/backends
)

target_include_directories(math137 PUBLIC external/math137/include)
target_link_libraries(imgui PRIVATE SDL3::SDL3)
# Add the executable
add_executable(sample_sdl_window
    main.cpp
    core/App.cpp
    core/Robot.cpp
    core/GeometryUtils.cpp
    core/PathPlanner.cpp
    core/Renderer.cpp
)

# Link SDL3
target_link_libraries(sample_sdl_window
    SDL3::SDL3
    imgui
    math137
)
