cmake_minimum_required(VERSION 3.20)
project(battery_module_thermal LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(BPACK_BUILD_GUI "Build the interactive window (raylib)" ON)
option(BPACK_BUILD_TESTS "Build the unit tests (GoogleTest)" ON)

include(FetchContent)
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

# Eigen is header-only: download it, but do not run its own CMake project.
FetchContent_Declare(eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(eigen)
add_library(eigen_headers INTERFACE)
target_include_directories(eigen_headers SYSTEM INTERFACE ${eigen_SOURCE_DIR})

# ---- core library: physics and numerics, no graphics ----
add_library(bpack
  src/core/geometry.cpp
  src/core/electric.cpp
  src/core/thermal.cpp
  src/core/simulation.cpp
  src/core/output.cpp)
target_include_directories(bpack PUBLIC src)
target_link_libraries(bpack PUBLIC eigen_headers)
if(MSVC)
  target_compile_options(bpack PRIVATE /W4)
else()
  target_compile_options(bpack PRIVATE -Wall -Wextra -Wpedantic)
endif()

# ---- command-line runner: scenario -> PNG + CSV ----
add_executable(bpack_sim app/cli/main.cpp)
target_link_libraries(bpack_sim PRIVATE bpack)

# ---- interactive window ----
if(BPACK_BUILD_GUI)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(raylib
    URL https://github.com/raysan5/raylib/archive/refs/tags/5.5.tar.gz)
  FetchContent_Declare(raygui
    URL https://github.com/raysan5/raygui/archive/refs/tags/4.0.tar.gz
    SOURCE_SUBDIR do-not-configure)
  # Inter font (SIL Open Font License), used by the window only
  FetchContent_Declare(inter
    URL https://github.com/rsms/inter/releases/download/v4.0/Inter-4.0.zip
    SOURCE_SUBDIR do-not-configure)
  FetchContent_MakeAvailable(raylib raygui inter)
  add_executable(bpack_gui app/gui/main.cpp)
  target_include_directories(bpack_gui SYSTEM PRIVATE ${raygui_SOURCE_DIR}/src)
  target_link_libraries(bpack_gui PRIVATE bpack raylib)
  target_compile_definitions(bpack_gui PRIVATE
    BPACK_FONT_REGULAR="${inter_SOURCE_DIR}/extras/ttf/Inter-Regular.ttf"
    BPACK_FONT_BOLD="${inter_SOURCE_DIR}/extras/ttf/Inter-SemiBold.ttf")
endif()

# ---- tests ----
if(BPACK_BUILD_TESTS)
  enable_testing()
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz)
  FetchContent_MakeAvailable(googletest)
  add_executable(bpack_tests tests/test_core.cpp)
  target_link_libraries(bpack_tests PRIVATE bpack GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(bpack_tests)
endif()
