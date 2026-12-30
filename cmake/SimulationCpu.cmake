# Locate the C SDK in the selected Linux wheel without importing Python
# bindings, initializing a renderer, or probing for CUDA.
set(_mujoco_version 3.9.0)
execute_process(
  COMMAND "${IRMV_SIMULATION_PYTHON}" -c [=[
from importlib.metadata import distribution
import sys
wheel = distribution('mujoco')
if wheel.version != sys.argv[1]:
    sys.exit(f'Expected mujoco=={sys.argv[1]}, found {wheel.version}')
print(wheel.locate_file('mujoco').resolve())
]=] "${_mujoco_version}"
  OUTPUT_VARIABLE _mujoco_dir OUTPUT_STRIP_TRAILING_WHITESPACE
  COMMAND_ERROR_IS_FATAL ANY)
set(_mujoco_library "${_mujoco_dir}/libmujoco.so.${_mujoco_version}")
if(NOT EXISTS "${_mujoco_dir}/include/mujoco/mujoco.h" OR
   NOT EXISTS "${_mujoco_library}")
  message(FATAL_ERROR "Missing MuJoCo C SDK in ${_mujoco_dir}")
endif()
add_library(IRMV::mujoco SHARED IMPORTED)
set_target_properties(IRMV::mujoco PROPERTIES
  IMPORTED_LOCATION "${_mujoco_library}"
  INTERFACE_INCLUDE_DIRECTORIES "${_mujoco_dir}/include")

add_library(irmv_simulation_cpu STATIC
  src/simulation/native_coordinator.cpp
  src/simulation/cpu_engine.cpp
  src/simulation/native_record.cpp)
target_include_directories(irmv_simulation_cpu PUBLIC "${PROJECT_SOURCE_DIR}/src/simulation")
target_link_libraries(irmv_simulation_cpu PUBLIC
  irmv_simulation_barrier irmv_simulation_codec nlohmann_json::nlohmann_json
  IRMV::mujoco Threads::Threads)
add_executable(simulation_cpu src/simulation/native_main.cpp)
target_link_libraries(simulation_cpu PRIVATE irmv_simulation_cpu)
irmv_add_build_identity_gate(simulation_cpu)

if(IRMV_INSTALL_SIMULATION AND TARGET application)
  set_target_properties(simulation_cpu PROPERTIES
    INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
  install(TARGETS simulation_cpu RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
  install(FILES "${_mujoco_library}" DESTINATION "${CMAKE_INSTALL_LIBDIR}")
  file(GLOB _mujoco_licenses
    "${_mujoco_dir}-${_mujoco_version}.dist-info/LICENSE*"
    "${_mujoco_dir}-${_mujoco_version}.dist-info/licenses/LICENSE*")
  install(FILES ${_mujoco_licenses} DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/mujoco")
endif()

function(irmv_add_simulation_cpu_test name)
  add_executable(${name} tests/unit/${name}.cpp)
  target_include_directories(${name} PRIVATE "${PROJECT_SOURCE_DIR}/tests")
  target_link_libraries(${name} PRIVATE irmv_simulation_cpu)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS core TIMEOUT 30
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}")
endfunction()
irmv_add_simulation_cpu_test(simulation_cpu_engine_test)
irmv_add_simulation_cpu_test(simulation_native_record_test)
irmv_add_simulation_cpu_test(native_coordinator_test)

if(TARGET robot_runtime AND TARGET application)
  add_test(NAME simulation_cpu_test COMMAND "${IRMV_SIMULATION_PYTHON}"
    "${PROJECT_SOURCE_DIR}/tests/integration/simulation_cpu_test.py"
    "${CMAKE_CURRENT_BINARY_DIR}")
  set_tests_properties(simulation_cpu_test PROPERTIES LABELS integration
    RUN_SERIAL TRUE TIMEOUT 60 WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}")
endif()
