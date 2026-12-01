# Real hardware dependencies.
#
# The default build is fake-only: it neither fetches nor links the vendor CAN-FD
# library, the upstream runtime I/O or the IMU driver. Turning
# IRMV_ENABLE_REAL_BACKEND on makes those dependencies required and fails the
# configuration when their provenance cannot be checked; there is no empty-value
# escape hatch.
#
# The pins are read from deps/hardware-pins.json. The cache variables below may
# only repeat a manifest value: a different value is an error, not an override.
#
# This file is the single place that validates the Real inputs. It records the
# effective values it accepted (the pins bytes and digest, the resolved checkout
# roots and HEADs, the vendor library digest) in `IRMV_VALIDATED_*` variables so
# the build manifest consumes that record instead of reading the pins again.
# With IRMV_REQUIRE_CLEAN_BUILD=ON the checkouts must also be clean, and
# BuildIdentity re-checks the recorded pins/vendor digests and checkout
# HEAD/cleanliness on every release build. A development build keeps the
# configure-time record immutable for the life of the build tree.

include_guard(GLOBAL)

set(IRMV_IRMV_CONTROL_SOURCE_DIR
    "${PROJECT_SOURCE_DIR}/deps/irmv_control"
    CACHE PATH "IRMVControl checkout that provides IRMVControl::runtime_io")

set(IRMV_YIS_IMU_SOURCE_DIR
    "${PROJECT_SOURCE_DIR}/deps/yis_imu_driver"
    CACHE PATH "Pinned yis_imu_driver checkout")

set(IRMV_IRMV_CONTROL_COMMIT
    ""
    CACHE STRING "Optional repeat of the manifest IRMVControl commit; must match")

set(IRMV_YIS_IMU_COMMIT
    ""
    CACHE STRING "Optional repeat of the manifest YIS commit; must match")

set(IRMV_PINS_FILE
    "${PROJECT_SOURCE_DIR}/deps/hardware-pins.json"
    CACHE FILEPATH "Manifest of the real dependency pins")

# One unambiguous pins path: the build manifest and the validation below must
# read the same file even when the caller passes a relative override. Resolve it
# against the project source, the location of the default above.
if(NOT IS_ABSOLUTE "${IRMV_PINS_FILE}")
  get_filename_component(IRMV_PINS_FILE "${IRMV_PINS_FILE}" ABSOLUTE
                         BASE_DIR "${PROJECT_SOURCE_DIR}")
  set(IRMV_PINS_FILE
      "${IRMV_PINS_FILE}"
      CACHE FILEPATH "Manifest of the real dependency pins" FORCE)
endif()

# Read and digest the pins file once: the manifest's `pins_sha256` is the
# SHA-256 of exactly the bytes that were parsed for validation.
function(irmv_read_pins out_irmv_commit out_yis_commit out_vendor_sha
         out_vendor_machine out_pins_file out_pins_sha256)
  set(pins_file "${IRMV_PINS_FILE}")
  if(NOT EXISTS "${pins_file}")
    message(FATAL_ERROR "${pins_file} is missing; real dependencies cannot be verified")
  endif()
  file(READ "${pins_file}" pins)
  string(SHA256 pins_sha256 "${pins}")
  string(JSON irmv_commit GET "${pins}" irmv_control commit)
  string(JSON yis_commit GET "${pins}" yis_imu_driver commit)
  string(JSON vendor_sha GET "${pins}" vendor_library sha256)
  string(JSON vendor_machine GET "${pins}" vendor_library elf_machine)
  if(NOT vendor_machine MATCHES "^[0-9]+$")
    message(
      FATAL_ERROR
        "${pins_file}: vendor_library.elf_machine must be a number, got ${vendor_machine}"
    )
  endif()
  set(${out_irmv_commit}
      "${irmv_commit}"
      PARENT_SCOPE)
  set(${out_yis_commit}
      "${yis_commit}"
      PARENT_SCOPE)
  set(${out_vendor_sha}
      "${vendor_sha}"
      PARENT_SCOPE)
  set(${out_vendor_machine}
      "${vendor_machine}"
      PARENT_SCOPE)
  set(${out_pins_file}
      "${pins_file}"
      PARENT_SCOPE)
  set(${out_pins_sha256}
      "${pins_sha256}"
      PARENT_SCOPE)
endfunction()

function(irmv_require_checkout option directory commit out_head)
  if(NOT IS_DIRECTORY "${directory}")
    message(FATAL_ERROR "${option} does not exist: ${directory}")
  endif()
  execute_process(
    COMMAND git -C "${directory}" rev-parse HEAD
    RESULT_VARIABLE git_result
    OUTPUT_VARIABLE actual_commit
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  if(NOT git_result EQUAL 0)
    message(FATAL_ERROR "${option} is not a git checkout: ${directory}")
  endif()
  if(NOT actual_commit STREQUAL commit)
    message(
      FATAL_ERROR
        "${option} is at ${actual_commit}, not the pinned commit ${commit}")
  endif()
  set(${out_head}
      "${actual_commit}"
      PARENT_SCOPE)
endfunction()

# Tracked modifications inside a pinned checkout make the release inputs
# unnameable. Untracked content (a local build directory, a scratch file) is
# ignored, matching the SDK source-tree rule.
function(irmv_require_checkout_clean option directory)
  execute_process(
    COMMAND git -C "${directory}" status --porcelain --untracked-files=no
    RESULT_VARIABLE status_result
    OUTPUT_VARIABLE status
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  if(NOT status_result EQUAL 0)
    message(FATAL_ERROR "cannot inspect ${option}: ${directory}")
  endif()
  if(NOT status STREQUAL "")
    message(
      FATAL_ERROR
        "${option} has tracked modifications; a release build requires clean pinned dependencies: ${directory}"
    )
  endif()
endfunction()

function(irmv_require_real_dependency out_vendor_path out_vendor_dir)
  irmv_read_pins(irmv_commit yis_commit vendor_sha vendor_machine pins_file
                 pins_sha256)

  if(IRMV_IRMV_CONTROL_COMMIT AND NOT IRMV_IRMV_CONTROL_COMMIT STREQUAL
     irmv_commit)
    message(
      FATAL_ERROR
        "IRMV_IRMV_CONTROL_COMMIT=${IRMV_IRMV_CONTROL_COMMIT} does not match the manifest pin ${irmv_commit}"
    )
  endif()
  if(IRMV_YIS_IMU_COMMIT AND NOT IRMV_YIS_IMU_COMMIT STREQUAL yis_commit)
    message(
      FATAL_ERROR
        "IRMV_YIS_IMU_COMMIT=${IRMV_YIS_IMU_COMMIT} does not match the manifest pin ${yis_commit}"
    )
  endif()

  # Resolve the cache entries once and validate the canonical roots. The cache
  # may name a symlink; a retarget after configure must not change which source
  # tree the build compiles or which vendor file the link names.
  get_filename_component(control_root "${IRMV_IRMV_CONTROL_SOURCE_DIR}" REALPATH)
  get_filename_component(yis_root "${IRMV_YIS_IMU_SOURCE_DIR}" REALPATH)
  irmv_require_checkout(IRMV_IRMV_CONTROL_SOURCE_DIR "${control_root}"
                        "${irmv_commit}" control_head)
  irmv_require_checkout(IRMV_YIS_IMU_SOURCE_DIR "${yis_root}" "${yis_commit}"
                        yis_head)
  if(IRMV_REQUIRE_CLEAN_BUILD)
    irmv_require_checkout_clean(IRMV_IRMV_CONTROL_SOURCE_DIR "${control_root}")
    irmv_require_checkout_clean(IRMV_YIS_IMU_SOURCE_DIR "${yis_root}")
  endif()

  if(NOT EXISTS "${control_root}/include/hardware/runtime_io.h")
    message(
      FATAL_ERROR
        "${control_root} does not provide include/hardware/runtime_io.h")
  endif()

  set(vendor
      "${control_root}/ThirdParty/controlcanfd/libs/libcontrolcanfd.so")
  if(NOT EXISTS "${vendor}")
    message(FATAL_ERROR "vendor library is missing: ${vendor}")
  endif()
  file(SHA256 "${vendor}" actual_sha)
  if(NOT actual_sha STREQUAL vendor_sha)
    message(
      FATAL_ERROR
        "vendor library SHA-256 ${actual_sha} does not match the manifest ${vendor_sha}"
    )
  endif()
  execute_process(
    COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tools/check_elf_machine.py" "${vendor}"
            "${vendor_machine}"
    RESULT_VARIABLE elf_result
    OUTPUT_VARIABLE elf_output
    ERROR_VARIABLE elf_error)
  if(NOT elf_result EQUAL 0)
    message(
      FATAL_ERROR
        "vendor library architecture check failed: ${elf_error}${elf_output}")
  endif()

  get_filename_component(vendor_real "${vendor}" REALPATH)
  get_filename_component(vendor_dir "${vendor_real}" DIRECTORY)

  # The validated record the manifest consumes. No later step re-reads the pins
  # for these values during configure.
  set(IRMV_VALIDATED_PINS_FILE
      "${pins_file}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_PINS_SHA256
      "${pins_sha256}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_IRMV_CONTROL_PATH
      "${control_root}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_IRMV_CONTROL_COMMIT
      "${control_head}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_YIS_IMU_PATH
      "${yis_root}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_YIS_IMU_COMMIT
      "${yis_head}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_VENDOR_PATH
      "${vendor_real}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_VENDOR_SHA256
      "${vendor_sha}"
      PARENT_SCOPE)
  set(IRMV_VALIDATED_VENDOR_ELF_MACHINE
      "${vendor_machine}"
      PARENT_SCOPE)

  set(${out_vendor_path}
      "${vendor_real}"
      PARENT_SCOPE)
  set(${out_vendor_dir}
      "${vendor_dir}"
      PARENT_SCOPE)
endfunction()

function(irmv_make_real_backend_available)
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  irmv_require_real_dependency(vendor_path vendor_dir)

  # Hand the validated record to the top-level directory (where the build
  # identity is defined) so its manifest embeds these exact values.
  foreach(
    _validated
    IRMV_VALIDATED_PINS_FILE
    IRMV_VALIDATED_PINS_SHA256
    IRMV_VALIDATED_IRMV_CONTROL_PATH
    IRMV_VALIDATED_IRMV_CONTROL_COMMIT
    IRMV_VALIDATED_YIS_IMU_PATH
    IRMV_VALIDATED_YIS_IMU_COMMIT
    IRMV_VALIDATED_VENDOR_PATH
    IRMV_VALIDATED_VENDOR_SHA256
    IRMV_VALIDATED_VENDOR_ELF_MACHINE
  )
    set(${_validated}
        "${${_validated}}"
        PARENT_SCOPE)
  endforeach()

  # The SDK owns installation: the upstream package rules are disabled so an
  # embedded checkout cannot install a half-populated package or write a build
  # script into the dependency source tree.
  set(ENABLE_INSTALL
      OFF
      CACHE BOOL "" FORCE)
  set(ENABLE_BUILD_SCRIPT
      OFF
      CACHE BOOL "" FORCE)
  set(ENABLE_PYBINDING
      OFF
      CACHE BOOL "" FORCE)
  set(ENABLE_EXAMPLE
      OFF
      CACHE BOOL "" FORCE)
  set(ENABLE_TEST
      OFF
      CACHE BOOL "" FORCE)
  # Build from the canonical roots that were validated, never from the cache
  # entry the caller supplied: a symlink retargeted after configure would
  # otherwise select a different checkout for the same build tree.
  set(IRMV_YIS_IMU_SOURCE_DIR
      "${IRMV_VALIDATED_YIS_IMU_PATH}"
      CACHE PATH "Pinned yis_imu_driver checkout" FORCE)
  add_subdirectory("${IRMV_VALIDATED_IRMV_CONTROL_PATH}"
                   "${CMAKE_BINARY_DIR}/irmv_control")
  # The vendor import is created by the upstream package from its own source
  # path. Bind it back to the digest that HardwareDependencies verified so a
  # symlinked or replaced vendor file cannot be linked by its unverified name.
  if(NOT TARGET controlcanfd)
    message(
      FATAL_ERROR
        "IRMVControl did not define the controlcanfd imported target")
  endif()
  get_target_property(controlcanfd_imported controlcanfd IMPORTED)
  if(NOT controlcanfd_imported)
    message(FATAL_ERROR "controlcanfd must remain an imported target")
  endif()
  set_target_properties(
    controlcanfd
    PROPERTIES IMPORTED_LOCATION "${IRMV_VALIDATED_VENDOR_PATH}")
  # The embedded IMU project inherits an empty rpath item from its own package
  # configuration. Pin the build-tree rpath to the one directory that holds
  # libserial, so the installed dependency scan never sees an empty entry.
  if(TARGET yis_imu_driver)
    set_target_properties(
      yis_imu_driver PROPERTIES
      SKIP_BUILD_RPATH TRUE
      INSTALL_RPATH "$ORIGIN")
    set_target_properties(serial PROPERTIES INSTALL_RPATH "$ORIGIN")
    target_link_options(
      yis_imu_driver PRIVATE "-Wl,-rpath,${CMAKE_BINARY_DIR}/yis_imu")
  endif()
  set(IRMV_HAS_REAL_BACKEND
      TRUE
      PARENT_SCOPE)
  set(IRMV_VENDOR_LIBRARY
      "${vendor_path}"
      PARENT_SCOPE)
  set(IRMV_VENDOR_LIBRARY_DIR
      "${vendor_dir}"
      PARENT_SCOPE)
endfunction()
