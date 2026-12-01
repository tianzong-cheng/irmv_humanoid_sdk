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
# The manifest is also the release gate: with `IRMV_REQUIRE_CLEAN_BUILD=ON` a
# configure from an unknown revision or a dirty source tree fails instead of
# producing a binary whose identity cannot name its inputs.
#
# The module is also a generator script:
#
#   cmake -DIRMV_BUILD_IDENTITY_SOURCE_DIR=<source>
#         -DIRMV_BUILD_IDENTITY_OUTPUT=<build identity.cpp>
#         -P cmake/BuildIdentity.cmake
#
# The resolution is deliberately conservative. A source tree is accepted only
# when Git reports that the tree itself is the repository root: a copy whose
# .git was removed must not inherit the revision of whatever repository happens
# to contain it. Any failure - no Git, no repository, no commit - is "unknown",
# never a guessed or stale hash.

option(IRMV_REQUIRE_CLEAN_BUILD
       "Refuse to configure when the build identity is unknown or dirty" OFF)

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
# local notes file does not change the source that produced the binary.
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

function(_irmv_build_identity_pin source_dir path out_value)
  set(_value "unknown")
  set(_manifest "${source_dir}/deps/hardware-pins.json")
  if(EXISTS "${_manifest}")
    file(READ "${_manifest}" _json)
    string(JSON _parsed ERROR_VARIABLE _error GET "${_json}" ${path})
    if(NOT _error)
      set(_value "${_parsed}")
    endif()
  endif()
  set(${out_value}
      "${_value}"
      PARENT_SCOPE
  )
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
      PARENT_SCOPE
  )
endfunction()

function(_irmv_build_identity_write source_dir sha output_file)
  _irmv_build_identity_dirty("${source_dir}" "${sha}" _dirty)
  _irmv_build_identity_pin("${source_dir}" "irmv_control;commit"
                           _control_commit)
  _irmv_build_identity_pin("${source_dir}" "yis_imu_driver;commit"
                           _imu_commit)
  _irmv_build_identity_pin("${source_dir}" "vendor_library;sha256"
                           _vendor_sha)
  # The build-time custom command runs in script mode, where the configure
  # variables are absent; it passes the same values through these explicit
  # variables so the manifest does not degrade on an incremental build.
  if(DEFINED IRMV_BUILD_IDENTITY_BUILD_TYPE)
    set(_build_type "${IRMV_BUILD_IDENTITY_BUILD_TYPE}")
  elseif(DEFINED CMAKE_BUILD_TYPE AND NOT CMAKE_BUILD_TYPE STREQUAL "")
    set(_build_type "${CMAKE_BUILD_TYPE}")
  else()
    set(_build_type "unspecified")
  endif()
  if(DEFINED IRMV_BUILD_IDENTITY_COMPILER)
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
  if(DEFINED IRMV_BUILD_IDENTITY_ONNX_VERSION)
    set(_onnx_version "${IRMV_BUILD_IDENTITY_ONNX_VERSION}")
  elseif(DEFINED IRMV_ONNXRUNTIME_VERSION)
    set(_onnx_version "${IRMV_ONNXRUNTIME_VERSION}")
  else()
    set(_onnx_version "unknown")
  endif()
  if(DEFINED IRMV_BUILD_IDENTITY_JSON_COMMIT)
    set(_json_commit "${IRMV_BUILD_IDENTITY_JSON_COMMIT}")
  elseif(DEFINED IRMV_NLOHMANN_JSON_COMMIT)
    set(_json_commit "${IRMV_NLOHMANN_JSON_COMMIT}")
  else()
    set(_json_commit "unknown")
  endif()

  _irmv_build_identity_json_escape("${sha}" _sha_json)
  _irmv_build_identity_json_escape("${_dirty}" _dirty_json)
  _irmv_build_identity_json_escape("${_build_type}" _build_type_json)
  _irmv_build_identity_json_escape("${_compiler}" _compiler_json)
  _irmv_build_identity_json_escape("${_dds_version}" _dds_version_json)
  _irmv_build_identity_json_escape("${_dds_commit}" _dds_commit_json)
  _irmv_build_identity_json_escape("${_dds_cxx_commit}" _dds_cxx_json)
  _irmv_build_identity_json_escape("${_onnx_version}" _onnx_json)
  _irmv_build_identity_json_escape("${_json_commit}" _json_commit_json)
  _irmv_build_identity_json_escape("${_control_commit}" _control_json)
  _irmv_build_identity_json_escape("${_imu_commit}" _imu_json)
  _irmv_build_identity_json_escape("${_vendor_sha}" _vendor_json)
  set(
    _manifest_json
    "{\"sdk_git_sha\":\"${_sha_json}\",\"source_dirty\":\"${_dirty_json}\",\"build_type\":\"${_build_type_json}\",\"compiler\":\"${_compiler_json}\",\"cyclonedds\":{\"version\":\"${_dds_version_json}\",\"c\":\"${_dds_commit_json}\",\"cxx\":\"${_dds_cxx_json}\"},\"nlohmann_json\":\"${_json_commit_json}\",\"onnxruntime\":\"${_onnx_json}\",\"irmv_control\":\"${_control_json}\",\"yis_imu_driver\":\"${_imu_json}\",\"vendor_library_sha256\":\"${_vendor_json}\"}"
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
    _irmv_build_identity_dirty("${_source_dir}" "${_sha}" _release_dirty)
    if(_sha STREQUAL "unknown" OR NOT _release_dirty STREQUAL "FALSE")
      message(
        FATAL_ERROR
          "IRMV_REQUIRE_CLEAN_BUILD=ON but the build identity is ${_sha} and "
          "the source tree is ${_release_dirty}; a release build must name a "
          "commit and a clean source tree")
    endif()
  endif()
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
  add_custom_command(
    OUTPUT "${_generated}"
    COMMAND
      "${CMAKE_COMMAND}"
      "-DIRMV_BUILD_IDENTITY_SOURCE_DIR=${_source_dir}"
      "-DIRMV_BUILD_IDENTITY_OUTPUT=${_generated}"
      "-DIRMV_BUILD_IDENTITY_BUILD_TYPE=${CMAKE_BUILD_TYPE}"
      "-DIRMV_BUILD_IDENTITY_COMPILER=${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}"
      "-DIRMV_BUILD_IDENTITY_DDS_VERSION=${IRMV_CYCLONEDDS_VERSION}"
      "-DIRMV_BUILD_IDENTITY_DDS_COMMIT=${IRMV_CYCLONEDDS_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_DDS_CXX_COMMIT=${IRMV_CYCLONEDDS_CXX_COMMIT}"
      "-DIRMV_BUILD_IDENTITY_ONNX_VERSION=${IRMV_ONNXRUNTIME_VERSION}"
      "-DIRMV_BUILD_IDENTITY_JSON_COMMIT=${IRMV_NLOHMANN_JSON_COMMIT}"
      -P "${_module}"
    DEPENDS "${_stamp}" "${_module}"
    COMMENT "Recording the SDK build identity"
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
  _irmv_build_identity_write("${IRMV_BUILD_IDENTITY_SOURCE_DIR}" "${_sha}"
                             "${IRMV_BUILD_IDENTITY_OUTPUT}")
  return()
endif()
