cmake_minimum_required(VERSION 3.16)
project(nexus_world C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(NEXUS_VIEWER "Build the optional Win32+OpenGL viewer (Windows only)" OFF)
option(NEXUS_BUILD_TESTS "Build tests and benchmarks" ON)
option(NEXUS_OPENMP "Use OpenMP for batched stepping" ON)

set(NW_SOURCES
  src/core/world.c
  src/core/arena.c
  src/core/determinism.c
  src/core/shm_win32.c
  src/sim/chunk_world.c
  src/sim/xpbd_physics.c
  src/sim/stress_shelter.c
  src/sim/goal_vm.c
  src/perception/raycast_avx2.c
  src/perception/local_occ.c
  src/verify/blueprint_gate.c
  src/export/glb_writer.c)

add_library(nexus_world SHARED ${NW_SOURCES})
add_library(nexus_world_include INTERFACE)
target_include_directories(nexus_world_include INTERFACE include)

target_compile_definitions(nexus_world PRIVATE NEXUS_WORLD_BUILD_DLL=1)

if(MSVC)
  target_compile_options(nexus_world PRIVATE /O2 /arch:AVX2 /fp:precise /W4)
  if(NEXUS_OPENMP)
    target_compile_options(nexus_world PRIVATE /openmp)
  endif()
else()
  target_compile_options(nexus_world PRIVATE -O3 -fno-fast-math -ffp-contract=off -Wall -Wextra)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    target_compile_options(nexus_world PRIVATE -mavx2 -mfma)
  endif()
endif()

if(NEXUS_OPENMP AND NOT MSVC)
  find_package(OpenMP)
  if(OpenMP_C_FOUND)
    target_link_libraries(nexus_world PRIVATE OpenMP::OpenMP_C)
  endif()
endif()

if(NOT WIN32)
  target_link_libraries(nexus_world PRIVATE m rt)
endif()

target_include_directories(nexus_world PUBLIC include)

if(NEXUS_VIEWER)
  if(WIN32)
    add_executable(nexus_viewer viewer/win32_gl_viewer.c)
    # WinMain entry point: without the Windows subsystem the MSVC
    # linker fails with LNK2019 (unresolved `main`).
    set_target_properties(nexus_viewer PROPERTIES WIN32_EXECUTABLE TRUE)
    target_link_libraries(nexus_viewer PRIVATE nexus_world opengl32 user32 gdi32)
  else()
    message(WARNING "NEXUS_VIEWER is Windows-only; skipping viewer target")
  endif()
endif()

add_executable(nexus_cli tools/nexus_cli.c)
target_link_libraries(nexus_cli PRIVATE nexus_world)

if(NEXUS_BUILD_TESTS)
  enable_testing()
  add_executable(test_determinism tests/test_determinism.c)
  target_link_libraries(test_determinism PRIVATE nexus_world)
  add_test(NAME determinism COMMAND test_determinism)
  add_executable(bench_throughput tests/bench_throughput.c)
  target_link_libraries(bench_throughput PRIVATE nexus_world)
  # Differential ray fuzz + solid_count audit: compiles the engine
  # sources directly into the test (internal entry points reachable on
  # every platform); NW_API_EMPTY strips dllspec decorations.
  add_executable(test_ray_fuzz tests/test_ray_fuzz.c ${NW_SOURCES})
  target_compile_definitions(test_ray_fuzz PRIVATE NW_API_EMPTY=1)
  target_include_directories(test_ray_fuzz PRIVATE include)
  if(MSVC)
    target_compile_options(test_ray_fuzz PRIVATE /O2 /arch:AVX2 /fp:precise /W4 /openmp)
  else()
    target_compile_options(test_ray_fuzz PRIVATE -O3 -fno-fast-math -ffp-contract=off -Wall -Wextra)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(test_ray_fuzz PRIVATE -mavx2 -mfma)
    endif()
    target_link_libraries(test_ray_fuzz PRIVATE m rt)
  endif()
  add_test(NAME ray_fuzz COMMAND test_ray_fuzz)
endif()

install(TARGETS nexus_world DESTINATION lib)
install(FILES include/nexus_world.h include/nexus_shm.h DESTINATION include)
