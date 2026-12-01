# The SDK revision and build manifest embedded in every build, without a forced
# relink.
#
# The generated C++ source lives in the build tree:
#
#   <build>/generated/build_identity.cpp
#
# `irmv_add_build_identity(<library target>)` defines that library and an
# always-run `<target>_revision` target. The check target runs Git on every
# build; the generator compares the new source with the file already there and
# writes only when its content changed. An unchanged repository therefore leaves
# the file's timestamp alone and does not cause a relink, while a new commit is
# compiled by the next incremental build.
#
# `irmv_add_build_identity_gate(<binary target>)` makes a shipped binary that
# does not link the manifest depend on an always-run invocation of the same
# generator in a release build. Building that one target alone can therefore
# not produce a binary from an unknown or dirty tree.
#
# The manifest is also the release gate. With `IRMV_REQUIRE_CLEAN_BUILD=ON` a
# configure from an unknown revision or a dirty source tree fails, and the same
# check runs again on every build, so a tree that becomes dirty after a clean
# configure cannot produce a release binary either. A development build keeps
# `IRMV_REQUIRE_CLEAN_BUILD=OFF` and records `source_dirty=TRUE` instead.
#
# When the Real backend is enabled, HardwareDependencies validates the pins
# once and publishes the accepted record (resolved checkout roots and HEADs,
# pins bytes/digest, vendor path/digest/ELF machine); the manifest embeds that
# record instead of reading the pins again. A release build re-checks the
# recorded pins/vendor digests and the external checkout roots, HEADs and
# tracked cleanliness on every build. A development build does not re-check
# them: it keeps the configure-time record immutable for the life of the build
# tree and records the source tree's dirty state instead. A fake-only build
# records `"hardware":{"backend":"fake"}` and claims no vendored dependency.
# The ONNX Runtime version and archive digest and the salient build flags are
# recorded as well.
#
# The module is also a generator script:
#
#   cmake -DIRMV_BUILD_IDENTITY_SOURCE_DIR=<source>
#         -DIRMV_BUILD_IDENTITY_OUTPUT=<build identity.cpp>
#         [-DIRMV_BUILD_IDENTITY_REQUIRE_CLEAN=ON]
#         -P cmake/BuildIdentity.cmake
#
# The resolution is deliberately conservative. A source tree is accepted only
# when Git reports that the tree itself is the repository root: a copy whose
# .git was removed must not inherit the revision of whatever repository happens
# to contain it. Any failure - no Git, no repository, no commit - is "unknown",
# never a guessed or stale hash.

option(IRMV_REQUIRE_CLEAN_BUILD
       "Refuse to configure or build when the build identity is unknown or dirty"
       OFF)

function(_irmv_build_identity_resolve source_dir out_sha)
  set(_sha "unknown")
  if(IS_DIRECTORY "${source_dir}")
    find_program(_irmv_git_executable git)
    if(_irmv_git_executable)
      execute_process(
        COMMAND "${_irmv_git_executable}" -C "${source_dir}" rev-parse
                --show-toplevel
        RESULT_VARIABLE _top_result
        OUTPUT_VARIABLE _top
        ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE
      )
      if(_top_result EQUAL 0 AND NOT _top STREQUAL "")
        get_filename_component(_source_real "${source_dir}" REALPATH)
        get_filename_component(_top_real "${_top}" REALPATH)
        if(_source_real STREQUAL _top_real)
          execute_process(
            COMMAND "${_irmv_git_executable}" -C "${source_dir}" rev-parse HEAD
            RESULT_VARIABLE _head_result
            OUTPUT_VARIABLE _head
            ERROR_QUIET
            OUTPUT_STRIP_TRAILING_WHITESPACE
          )
          if(_head_result EQUAL 0 AND _head MATCHES "^[0-9a-f]+$")
            set(_sha "${_head}")
          endif()
        endif()
      endif()
    endif()
  endif()
  set(${out_sha}
      "${_sha}"
      PARENT_SCOPE
  )
endfunction()

# `TRUE`, `FALSE`, or `unknown`. Untracked files are ignored: a build tree or a
# local notes file does not change the source that produced the binary. The
# default submodule handling is the one that matters: Git reports a tracked
# modification inside a submodule but ignores untracked content there, so a
# dirty pinned dependency is never silently missed and a scratch file inside
# one does not dirty the release.
function(_irmv_build_identity_dirty source_dir sha out_dirty)
  set(_dirty "unknown")
  if(sha STREQUAL "unknown")
    set(${out_dirty}
        "${_dirty}"
        PARENT_SCOPE
    )
    return()
  endif()
  execute_process(
    COMMAND "${_irmv_git_executable}" -C "${source_dir}" status --porcelain
            --untracked-files=no
    RESULT_VARIABLE _status_result
    OUTPUT_VARIABLE _status
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE
  )
  if(_status_result EQUAL 0)
    if(_status STREQUAL "")
      set(_dirty "FALSE")
    else()
      set(_dirty "TRUE")
    endif()
  endif()
  set(${out_dirty}
      "${_dirty}"
      PARENT_SCOPE
  )
endfunction()

function(_irmv_build_identity_require_clean source_dir sha context)
  _irmv_build_identity_dirty("${source_dir}" "${sha}" _dirty)
  if("${sha}" STREQUAL "unknown" OR NOT _dirty STREQUAL "FALSE")
    message(
      FATAL_ERROR
        "IRMV_REQUIRE_CLEAN_BUILD=ON but the build identity is ${sha} and the "
        "source tree is ${_dirty} at ${context}; a release build must name a "
        "commit and a clean source tree")
  endif()
endfunction()

# The Real manifest embeds exactly the record that HardwareDependencies
# validated. This function only copies that record; it deliberately does not
# re-read the pins during configure, so a second parse can never disagree with
# the bytes that were accepted and checked against the linked vendor library.
function(_irmv_build_identity_capture_hardware)
  if(IRMV_ENABLE_REAL_BACKEND)
    set(_real TRUE)
  else()
    set(_real FALSE)
  endif()
  set(IRMV_BUILD_IDENTITY_REAL_BACKEND
      "${_real}"
      PARENT_SCOPE)
  if(NOT _real)
    return()
  endif()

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
    if(NOT DEFINED ${_validated} OR "${${_validated}}" STREQUAL "")
      message(
        FATAL_ERROR
          "IRMV_ENABLE_REAL_BACKEND=ON but ${_validated} is not set; "
          "irmv_make_real_backend_available must validate the hardware inputs "
          "before the build identity is defined")
    endif()
  endforeach()

  set(IRMV_BUILD_IDENTITY_PINS_FILE
      "${IRMV_VALIDATED_PINS_FILE}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_PINS_SHA256
      "${IRMV_VALIDATED_PINS_SHA256}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_IRMV_CONTROL_PATH
      "${IRMV_VALIDATED_IRMV_CONTROL_PATH}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_IRMV_CONTROL_COMMIT
      "${IRMV_VALIDATED_IRMV_CONTROL_COMMIT}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_YIS_IMU_PATH
      "${IRMV_VALIDATED_YIS_IMU_PATH}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_YIS_IMU_COMMIT
      "${IRMV_VALIDATED_YIS_IMU_COMMIT}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_VENDOR_PATH
      "${IRMV_VALIDATED_VENDOR_PATH}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_VENDOR_SHA256
      "${IRMV_VALIDATED_VENDOR_SHA256}"
      PARENT_SCOPE)
  set(IRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE
      "${IRMV_VALIDATED_VENDOR_ELF_MACHINE}"
      PARENT_SCOPE)
endfunction()

# Re-checks the recorded Real inputs during a release build: the pins bytes, the
# external checkout roots and their HEAD/cleanliness, and the vendor library
# digest. A development build deliberately does not call this; it keeps the
# configure-time record immutable for the life of the build tree.
function(_irmv_build_identity_verify_hardware)
  if(NOT EXISTS "${IRMV_BUILD_IDENTITY_PINS_FILE}")
    message(
      FATAL_ERROR
        "IRMV_REQUIRE_CLEAN_BUILD=ON: pins file ${IRMV_BUILD_IDENTITY_PINS_FILE} disappeared after configure"
    )
  endif()
  file(SHA256 "${IRMV_BUILD_IDENTITY_PINS_FILE}" _pins_sha256)
  if(NOT _pins_sha256 STREQUAL IRMV_BUILD_IDENTITY_PINS_SHA256)
    message(
      FATAL_ERROR
        "IRMV_REQUIRE_CLEAN_BUILD=ON: pins file ${IRMV_BUILD_IDENTITY_PINS_FILE} changed after configure (${_pins_sha256} != ${IRMV_BUILD_IDENTITY_PINS_SHA256})"
    )
  endif()

  foreach(
    _prefix
    IRMV_BUILD_IDENTITY_IRMV_CONTROL
    IRMV_BUILD_IDENTITY_YIS_IMU
  )
    set(_path "${${_prefix}_PATH}")
    set(_commit "${${_prefix}_COMMIT}")
    get_filename_component(_real "${_path}" REALPATH)
    if(NOT IS_DIRECTORY "${_real}" OR NOT _real STREQUAL _path)
      message(
        FATAL_ERROR
          "IRMV_REQUIRE_CLEAN_BUILD=ON: ${_prefix} checkout root ${_path} is missing or changed after configure"
      )
    endif()
    execute_process(
      COMMAND git -C "${_path}" rev-parse HEAD
      RESULT_VARIABLE _head_result
      OUTPUT_VARIABLE _head
      ERROR_QUIET
      OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(NOT _head_result EQUAL 0 OR NOT _head STREQUAL _commit)
      message(
        FATAL_ERROR
          "IRMV_REQUIRE_CLEAN_BUILD=ON: ${_prefix} is at ${_head}, not the validated ${_commit}"
      )
    endif()
    execute_process(
      COMMAND git -C "${_path}" status --porcelain --untracked-files=no
      RESULT_VARIABLE _status_result
      OUTPUT_VARIABLE _status
      ERROR_QUIET
      OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(NOT _status_result EQUAL 0 OR NOT _status STREQUAL "")
      message(
        FATAL_ERROR
          "IRMV_REQUIRE_CLEAN_BUILD=ON: ${_prefix} has tracked modifications after configure: ${_path}"
      )
    endif()
  endforeach()

  if(NOT EXISTS "${IRMV_BUILD_IDENTITY_VENDOR_PATH}")
    message(
      FATAL_ERROR
        "IRMV_REQUIRE_CLEAN_BUILD=ON: vendor library ${IRMV_BUILD_IDENTITY_VENDOR_PATH} disappeared after configure"
    )
  endif()
  file(SHA256 "${IRMV_BUILD_IDENTITY_VENDOR_PATH}" _vendor_sha256)
  if(NOT _vendor_sha256 STREQUAL IRMV_BUILD_IDENTITY_VENDOR_SHA256)
    message(
      FATAL_ERROR
        "IRMV_REQUIRE_CLEAN_BUILD=ON: vendor library ${IRMV_BUILD_IDENTITY_VENDOR_PATH} changed after configure (${_vendor_sha256} != ${IRMV_BUILD_IDENTITY_VENDOR_SHA256})"
    )
  endif()
endfunction()

function(_irmv_build_identity_json_escape value out_value)
  if(NOT DEFINED value)
    set(value "unknown")
  endif()
  string(REPLACE "\\" "\\\\" value "${value}")
  string(REPLACE "\"" "\\\"" value "${value}")
  string(REPLACE "\n" "\\n" value "${value}")
  set(${out_value}
      "${value}"
      PARENT_SCOPE)
endfunction()

function(_irmv_build_identity_json_bool value out_value)
  if(value)
    set(${out_value}
        "true"
        PARENT_SCOPE)
  else()
    set(${out_value}
        "false"
        PARENT_SCOPE)
  endif()
endfunction()

# A variable may only be "passed" as an empty -D from the build-time command
# line when the feature it describes is off. Normalize that to a literal.
function(_irmv_build_identity_text value fallback out_value)
  if(DEFINED value AND NOT "${value}" STREQUAL "")
    set(${out_value}
        "${value}"
        PARENT_SCOPE)
  elseif(DEFINED fallback AND NOT "${fallback}" STREQUAL "")
    set(${out_value}
        "${fallback}"
        PARENT_SCOPE)
  else()
    set(${out_value}
        "unknown"
        PARENT_SCOPE)
  endif()
endfunction()

function(_irmv_build_identity_write source_dir sha output_file)
  _irmv_build_identity_dirty("${source_dir}" "${sha}" _dirty)

  if(DEFINED IRMV_BUILD_IDENTITY_BUILD_TYPE
     AND NOT IRMV_BUILD_IDENTITY_BUILD_TYPE STREQUAL "")
    set(_build_type "${IRMV_BUILD_IDENTITY_BUILD_TYPE}")
  elseif(DEFINED CMAKE_BUILD_TYPE AND NOT CMAKE_BUILD_TYPE STREQUAL "")
    set(_build_type "${CMAKE_BUILD_TYPE}")
  else()
    set(_build_type "unspecified")
  endif()

  if(DEFINED IRMV_BUILD_IDENTITY_COMPILER
     AND NOT IRMV_BUILD_IDENTITY_COMPILER STREQUAL "")
    set(_compiler "${IRMV_BUILD_IDENTITY_COMPILER}")
  elseif(DEFINED CMAKE_CXX_COMPILER_ID)
    set(_compiler "${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
  else()
    set(_compiler "unknown")
  endif()

  if(DEFINED IRMV_BUILD_IDENTITY_DDS_VERSION)
    set(_dds_version "${IRMV_BUILD_IDENTITY_DDS_VERSION}")
    set(_dds_commit "${IRMV_BUILD_IDENTITY_DDS_COMMIT}")
    set(_dds_cxx_commit "${IRMV_BUILD_IDENTITY_DDS_CXX_COMMIT}")
  elseif(DEFINED IRMV_CYCLONEDDS_VERSION)
    set(_dds_version "${IRMV_CYCLONEDDS_VERSION}")
    set(_dds_commit "${IRMV_CYCLONEDDS_COMMIT}")
    set(_dds_cxx_commit "${IRMV_CYCLONEDDS_CXX_COMMIT}")
  else()
    set(_dds_version "unknown")
    set(_dds_commit "unknown")
    set(_dds_cxx_commit "unknown")
  endif()

  _irmv_build_identity_text("${IRMV_BUILD_IDENTITY_JSON_COMMIT}"
                            "${IRMV_NLOHMANN_JSON_COMMIT}" _json_commit)

  _irmv_build_identity_text("${IRMV_BUILD_IDENTITY_ONNX_VERSION}"
                            "${IRMV_ONNXRUNTIME_VERSION}" _onnx_version)
  _irmv_build_identity_text("${IRMV_BUILD_IDENTITY_ONNX_SHA256}"
                            "${IRMV_ONNXRUNTIME_SHA256}" _onnx_sha256)
  if(DEFINED IRMV_BUILD_IDENTITY_ONNX_USED)
    set(_onnx_used "${IRMV_BUILD_IDENTITY_ONNX_USED}")
  else()
    set(_onnx_used "${IRMV_BUILD_APPLICATION}")
  endif()

  if(DEFINED IRMV_BUILD_IDENTITY_APPLICATION)
    set(_application "${IRMV_BUILD_IDENTITY_APPLICATION}")
  else()
    set(_application "${IRMV_BUILD_APPLICATION}")
  endif()
  if(DEFINED IRMV_BUILD_IDENTITY_MAINTENANCE)
    set(_maintenance "${IRMV_BUILD_IDENTITY_MAINTENANCE}")
  else()
    set(_maintenance "${IRMV_BUILD_MAINTENANCE}")
  endif()
  _irmv_build_identity_text("${IRMV_BUILD_IDENTITY_SANITIZE}"
                            "${IRMV_SANITIZE}" _sanitize)
  if(DEFINED IRMV_BUILD_IDENTITY_REAL_BACKEND)
    set(_real "${IRMV_BUILD_IDENTITY_REAL_BACKEND}")
  else()
    set(_real "${IRMV_ENABLE_REAL_BACKEND}")
  endif()
  if(IRMV_BUILD_IDENTITY_REQUIRE_CLEAN OR IRMV_REQUIRE_CLEAN_BUILD)
    set(_clean_gate "required")
  else()
    set(_clean_gate "off")
  endif()

  _irmv_build_identity_json_escape("${sha}" _sha_json)
  _irmv_build_identity_json_escape("${_dirty}" _dirty_json)
  _irmv_build_identity_json_escape("${_clean_gate}" _clean_gate_json)
  _irmv_build_identity_json_escape("${_build_type}" _build_type_json)
  _irmv_build_identity_json_escape("${_compiler}" _compiler_json)
  _irmv_build_identity_json_escape("${_sanitize}" _sanitize_json)
  _irmv_build_identity_json_escape("${_dds_version}" _dds_version_json)
  _irmv_build_identity_json_escape("${_dds_commit}" _dds_commit_json)
  _irmv_build_identity_json_escape("${_dds_cxx_commit}" _dds_cxx_json)
  _irmv_build_identity_json_escape("${_json_commit}" _json_commit_json)
  _irmv_build_identity_json_escape("${_onnx_version}" _onnx_version_json)
  _irmv_build_identity_json_escape("${_onnx_sha256}" _onnx_sha_json)
  _irmv_build_identity_json_bool("${_real}" _real_json)
  _irmv_build_identity_json_bool("${_application}" _application_json)
  _irmv_build_identity_json_bool("${_maintenance}" _maintenance_json)
  _irmv_build_identity_json_bool("${_onnx_used}" _onnx_used_json)

  if(_real)
    foreach(_hardware_var IRMV_BUILD_IDENTITY_PINS_FILE
            IRMV_BUILD_IDENTITY_PINS_SHA256
            IRMV_BUILD_IDENTITY_IRMV_CONTROL_PATH
            IRMV_BUILD_IDENTITY_IRMV_CONTROL_COMMIT
            IRMV_BUILD_IDENTITY_YIS_IMU_PATH
            IRMV_BUILD_IDENTITY_YIS_IMU_COMMIT
            IRMV_BUILD_IDENTITY_VENDOR_PATH
            IRMV_BUILD_IDENTITY_VENDOR_SHA256
            IRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE)
      if(NOT DEFINED ${_hardware_var} OR "${${_hardware_var}}" STREQUAL "")
        message(
          FATAL_ERROR
            "IRMV_ENABLE_REAL_BACKEND=ON but ${_hardware_var} is not set; the "
            "build manifest cannot name the validated hardware inputs")
      endif()
      _irmv_build_identity_json_escape("${${_hardware_var}}"
                                       "${_hardware_var}_json")
    endforeach()
    if(NOT IRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE MATCHES "^[0-9]+$")
      message(
        FATAL_ERROR
          "vendor ELF machine ${IRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE} is not a number; the validated record is corrupted"
      )
    endif()
    set(
      _hardware_json
      "{\"backend\":\"real\",\"pins_file\":\"${IRMV_BUILD_IDENTITY_PINS_FILE_json}\",\"pins_sha256\":\"${IRMV_BUILD_IDENTITY_PINS_SHA256_json}\",\"irmv_control\":{\"path\":\"${IRMV_BUILD_IDENTITY_IRMV_CONTROL_PATH_json}\",\"commit\":\"${IRMV_BUILD_IDENTITY_IRMV_CONTROL_COMMIT_json}\"},\"yis_imu_driver\":{\"path\":\"${IRMV_BUILD_IDENTITY_YIS_IMU_PATH_json}\",\"commit\":\"${IRMV_BUILD_IDENTITY_YIS_IMU_COMMIT_json}\"},\"vendor_library\":{\"path\":\"${IRMV_BUILD_IDENTITY_VENDOR_PATH_json}\",\"sha256\":\"${IRMV_BUILD_IDENTITY_VENDOR_SHA256_json}\",\"elf_machine\":${IRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE}}}"
    )
  else()
    # A fake build links no vendor code and must not claim a dependency it does
    # not use, even when a pins file happens to exist in the source tree.
    set(_hardware_json "{\"backend\":\"fake\"}")
  endif()

  if(_onnx_used)
    set(
      _onnx_json
      "{\"used\":true,\"version\":\"${_onnx_version_json}\",\"sha256\":\"${_onnx_sha_json}\"}"
    )
  else()
    set(_onnx_json "{\"used\":false}")
  endif()

  set(
    _manifest_json
    "{\"schema\":\"irmv-build-manifest/2\",\"sdk_git_sha\":\"${_sha_json}\",\"source_dirty\":\"${_dirty_json}\",\"clean_gate\":\"${_clean_gate_json}\",\"build_type\":\"${_build_type_json}\",\"compiler\":\"${_compiler_json}\",\"flags\":{\"real_backend\":${_real_json},\"application\":${_application_json},\"maintenance\":${_maintenance_json},\"sanitize\":\"${_sanitize_json}\"},\"cyclonedds\":{\"version\":\"${_dds_version_json}\",\"c\":\"${_dds_commit_json}\",\"cxx\":\"${_dds_cxx_json}\"},\"nlohmann_json\":\"${_json_commit_json}\",\"onnxruntime\":${_onnx_json},\"hardware\":${_hardware_json}}"
  )
  _irmv_build_identity_json_escape("${_manifest_json}" _manifest_escaped)
  set(
    _content
    "// Generated by cmake/BuildIdentity.cmake from Git and the dependency pins.
// Do not edit: the build regenerates this file when its content changes.
#include <string_view>

#include \"irmv/build_identity.hpp\"

namespace irmv {
namespace {
constexpr char kSdkGitSha[] = \"${sha}\";
constexpr char kSdkSourceDirty[] = \"${_dirty}\";
constexpr char kSdkBuildManifest[] =
    \"${_manifest_escaped}\";
}  // namespace

std::string_view SdkGitSha() noexcept {
  return std::string_view(kSdkGitSha, sizeof(kSdkGitSha) - 1);
}

std::string_view SdkBuildSourceDirty() noexcept {
  return std::string_view(kSdkSourceDirty, sizeof(kSdkSourceDirty) - 1);
}

std::string_view SdkBuildManifestJson() noexcept {
  return std::string_view(kSdkBuildManifest, sizeof(kSdkBuildManifest) - 1);
}
}  // namespace irmv
"
  )
  set(_existing "")
  if(EXISTS "${output_file}")
    file(READ "${output_file}" _existing)
  endif()
  if(NOT _existing STREQUAL _content)
    get_filename_component(_directory "${output_file}" DIRECTORY)
    file(MAKE_DIRECTORY "${_directory}")
    file(WRITE "${output_file}" "${_content}")
  endif()
endfunction()

# The generator command, shared by the build-time source rule and the
# always-run gate below. Keeping one argument list means the gate checks exactly
# the inputs the compiled manifest uses; it cannot silently drift onto another
# pins file or checkout.
function(_irmv_build_identity_generator_arguments source_dir output out_args)
  set(_args
      "${CMAKE_COMMAND}"
      "-DIRMV_BUILD_IDENTITY_SOURCE_DIR=${source_dir}"
      "-DIRMV_BUILD_IDENTITY_OUTPUT=${output}"
      "-DIRMV_BUILD_IDENTITY_REQUIRE_CLEAN=${IRMV_REQUIRE_CLEAN_BUILD}"
      "-DIRMV_BUILD_IDENTITY_BUILD_TYPE=${CMAKE_BUILD_TYPE}"
      "-DIRMV_BUILD_IDENTITY_COMPILER=${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}"
      "-DIRMV_BUILD_IDENTITY_DDS_VERSION=${IRMV_CYCLONEDDS_VERSION}"
      "-DIRMV_BUILD_IDENTITY_DDS_COMMIT=${IRMV_CYCLONEDDS_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_DDS_CXX_COMMIT=${IRMV_CYCLONEDDS_CXX_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_JSON_COMMIT=${IRMV_NLOHMANN_JSON_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_APPLICATION=${IRMV_BUILD_APPLICATION}"
      "-DIRMV_BUILD_IDENTITY_MAINTENANCE=${IRMV_BUILD_MAINTENANCE}"
      "-DIRMV_BUILD_IDENTITY_SANITIZE=${IRMV_SANITIZE}"
      "-DIRMV_BUILD_IDENTITY_REAL_BACKEND=${IRMV_BUILD_IDENTITY_REAL_BACKEND}"
      "-DIRMV_BUILD_IDENTITY_PINS_FILE=${IRMV_BUILD_IDENTITY_PINS_FILE}"
      "-DIRMV_BUILD_IDENTITY_PINS_SHA256=${IRMV_BUILD_IDENTITY_PINS_SHA256}"
      "-DIRMV_BUILD_IDENTITY_IRMV_CONTROL_PATH=${IRMV_BUILD_IDENTITY_IRMV_CONTROL_PATH}"
      "-DIRMV_BUILD_IDENTITY_IRMV_CONTROL_COMMIT=${IRMV_BUILD_IDENTITY_IRMV_CONTROL_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_YIS_IMU_PATH=${IRMV_BUILD_IDENTITY_YIS_IMU_PATH}"
      "-DIRMV_BUILD_IDENTITY_YIS_IMU_COMMIT=${IRMV_BUILD_IDENTITY_YIS_IMU_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_VENDOR_PATH=${IRMV_BUILD_IDENTITY_VENDOR_PATH}"
      "-DIRMV_BUILD_IDENTITY_VENDOR_SHA256=${IRMV_BUILD_IDENTITY_VENDOR_SHA256}"
      "-DIRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE=${IRMV_BUILD_IDENTITY_VENDOR_ELF_MACHINE}"
      "-DIRMV_BUILD_IDENTITY_ONNX_VERSION=${IRMV_ONNXRUNTIME_VERSION}"
      "-DIRMV_BUILD_IDENTITY_ONNX_SHA256=${IRMV_ONNXRUNTIME_SHA256}"
      "-DIRMV_BUILD_IDENTITY_ONNX_USED=${IRMV_BUILD_APPLICATION}"
      -P "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/BuildIdentity.cmake"
  )
  set(${out_args}
      "${_args}"
      PARENT_SCOPE)
endfunction()

# Defines `<target>` as a static library carrying the generated identity. The
# source directory defaults to the including project's source tree; the second
# argument overrides it, which is how the test points the same module at a
# temporary repository.
function(irmv_add_build_identity target)
  if(TARGET "${target}")
    return()
  endif()
  set(_source_dir "${PROJECT_SOURCE_DIR}")
  if(ARGC GREATER 1)
    set(_source_dir "${ARGV1}")
  endif()
  set(_generated "${CMAKE_BINARY_DIR}/generated/build_identity.cpp")
  set(_stamp "${CMAKE_BINARY_DIR}/generated/build_identity_check.stamp")
  set(_module "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/BuildIdentity.cmake")

  # Generate at configure time so the source exists when the library target is
  # created. Both the configure-time write and the build-time rule content-
  # compare, so neither touches the file for an unchanged identity and no
  # relink is forced.
  _irmv_build_identity_resolve("${_source_dir}" _sha)
  if(IRMV_REQUIRE_CLEAN_BUILD)
    _irmv_build_identity_require_clean("${_source_dir}" "${_sha}" "configure")
  endif()
  _irmv_build_identity_capture_hardware()
  _irmv_build_identity_write("${_source_dir}" "${_sha}" "${_generated}")

  # The check target touches a stamp on every build; the generated source
  # depends on that stamp, so its rule runs every build as well. Declaring the
  # stamp as a byproduct is what makes the generator-independent ordering
  # explicit: the file dependency, not only a target-level ordering, tells both
  # Make and Ninja to run the check first and to re-examine the generated source
  # afterwards. Because the generator leaves an unchanged file's timestamp
  # alone, restat-aware generators stop there and do not relink.
  add_custom_target(
    "${target}_revision" ALL
    COMMAND "${CMAKE_COMMAND}" -E touch "${_stamp}"
    BYPRODUCTS "${_stamp}"
    COMMENT "Checking the SDK build identity"
    VERBATIM
  )
  _irmv_build_identity_generator_arguments("${_source_dir}" "${_generated}"
                                           _generator_arguments)
  # The same generator runs again here, so a tree that became dirty or lost its
  # Git metadata after configure fails every subsequent release build. In a
  # development build it merely refreshes the recorded dirty flag.
  add_custom_command(
    OUTPUT "${_generated}"
    COMMAND ${_generator_arguments}
    DEPENDS "${_stamp}" "${_module}"
    COMMENT "Recording the SDK build identity"
    VERBATIM
  )

  # A shipped target that does not link the manifest still has to run the same
  # release check. A target that only touches the stamp above is not enough:
  # building one named binary would never consume the generated source, so a
  # dirty tree could produce that binary unchecked. This always-run target
  # invokes the generator for a separate gate output instead of depending on a
  # file whose timestamp may already be current.
  set(_gate_output "${CMAKE_BINARY_DIR}/generated/build_identity_gate.cpp")
  _irmv_build_identity_generator_arguments("${_source_dir}" "${_gate_output}"
                                           _gate_arguments)
  add_custom_target(
    "${target}_gate"
    COMMAND ${_gate_arguments}
    COMMENT "Checking the SDK build identity gate"
    VERBATIM
  )

  add_library("${target}" STATIC "${_generated}")
  add_dependencies("${target}" "${target}_revision")
  target_compile_features("${target}" PRIVATE cxx_std_17)
  target_include_directories(
    "${target}"
    PUBLIC "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  )
endfunction()

# Makes a shipped binary build the generated-identity gate. The target does not
# link the manifest when it has no reason to print it; the dependency makes a
# release build of that binary fail on the same unknown/dirty tree the
# processes would reject. A development build keeps the gate off so it does not
# pay for a check whose answer it records instead.
function(irmv_add_build_identity_gate target)
  if(NOT TARGET "${target}")
    message(
      FATAL_ERROR
        "irmv_add_build_identity_gate(${target}) needs an existing target")
  endif()
  if(NOT IRMV_REQUIRE_CLEAN_BUILD)
    return()
  endif()
  if(NOT TARGET irmv_build_identity_gate)
    message(
      FATAL_ERROR
        "irmv_add_build_identity_gate(${target}) requires "
        "irmv_add_build_identity(irmv_build_identity) first")
  endif()
  add_dependencies("${target}" irmv_build_identity_gate)
endfunction()

if(CMAKE_SCRIPT_MODE_FILE)
  if(NOT DEFINED IRMV_BUILD_IDENTITY_SOURCE_DIR
     OR NOT DEFINED IRMV_BUILD_IDENTITY_OUTPUT
  )
    message(
      FATAL_ERROR
        "BuildIdentity.cmake needs IRMV_BUILD_IDENTITY_SOURCE_DIR and "
        "IRMV_BUILD_IDENTITY_OUTPUT in script mode")
  endif()
  _irmv_build_identity_resolve("${IRMV_BUILD_IDENTITY_SOURCE_DIR}" _sha)
  if(IRMV_BUILD_IDENTITY_REQUIRE_CLEAN OR IRMV_REQUIRE_CLEAN_BUILD)
    _irmv_build_identity_require_clean("${IRMV_BUILD_IDENTITY_SOURCE_DIR}"
                                       "${_sha}" "build")
    if(IRMV_BUILD_IDENTITY_REAL_BACKEND)
      _irmv_build_identity_verify_hardware()
    endif()
  endif()
  _irmv_build_identity_write("${IRMV_BUILD_IDENTITY_SOURCE_DIR}" "${_sha}"
                             "${IRMV_BUILD_IDENTITY_OUTPUT}")
  return()
endif()
