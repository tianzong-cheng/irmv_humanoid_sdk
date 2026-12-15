# ---------------------------------------------------------------------------
# Installation
# ---------------------------------------------------------------------------

# Installed layout of the two processes:
#
#   <prefix>/bin/robot_runtime      the lower layer
#   <prefix>/bin/application        the supervising upper layer
#   <prefix>/lib/                   the shared libraries they need and that are
#                                   not provided system-wide
#   <prefix>/etc/irmv/fake/{run,instance,model}.json
#   <prefix>/etc/irmv/schema/{run,instance,model,simulation}.json
#
# No production hardware instance is installed: a runnable Real file contains
# measured calibration and is provisioned by the operator, never shipped as a
# guessed sample.
#
# Deployment identity. The repository used to hard-code the `irmv` account and
# the vendor sample USB ids; the deployed Real machine uses `irmv-sdk`,
# `irmv-devices` and a different CAN-FD adapter. The installer passes the
# detected values, while a manual install can override these cache variables.
set(IRMV_SERVICE_USER "irmv-sdk"
    CACHE STRING "System account that runs the installed SDK")
set(IRMV_SERVICE_GROUP "irmv-sdk"
    CACHE STRING "Primary group of the installed SDK service account")
set(IRMV_DEVICE_GROUP "irmv-devices"
    CACHE STRING "Group that owns the CAN-FD and IMU device nodes")
set(IRMV_CAN_USB_ID "04d8:0053"
    CACHE STRING "USB vendor:product of the CAN-FD adapter (hex, four digits)")
set(IRMV_IMU_USB_ID "1a86:55d4"
    CACHE STRING "USB vendor:product of the IMU serial interface")

foreach(_irmv_identity IN ITEMS
        IRMV_SERVICE_USER IRMV_SERVICE_GROUP IRMV_DEVICE_GROUP)
  if(NOT "${${_irmv_identity}}" MATCHES "^[a-z_][a-z0-9_-]*$")
    message(FATAL_ERROR
      "${_irmv_identity}=${${_irmv_identity}} is not a valid account name")
  endif()
endforeach()

function(_irmv_usb_id_parts variable out_vendor out_product)
  set(_hex "[0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F]")
  if(NOT "${${variable}}" MATCHES "^(${_hex}):(${_hex})$")
    message(FATAL_ERROR
      "${variable}=${${variable}} must be four hex digits, ':', four hex digits")
  endif()
  string(TOLOWER "${CMAKE_MATCH_1}" _vendor)
  string(TOLOWER "${CMAKE_MATCH_2}" _product)
  set(${out_vendor} "${_vendor}" PARENT_SCOPE)
  set(${out_product} "${_product}" PARENT_SCOPE)
endfunction()

_irmv_usb_id_parts(IRMV_CAN_USB_ID IRMV_CAN_USB_VENDOR IRMV_CAN_USB_PRODUCT)
_irmv_usb_id_parts(IRMV_IMU_USB_ID IRMV_IMU_USB_VENDOR IRMV_IMU_USB_PRODUCT)

configure_file(
  "${PROJECT_SOURCE_DIR}/packaging/tmpfiles.d/irmv.conf.in"
  "${CMAKE_CURRENT_BINARY_DIR}/packaging/irmv.conf"
  @ONLY)
configure_file(
  "${PROJECT_SOURCE_DIR}/packaging/udev/99-irmv-usbcan.rules.in"
  "${CMAKE_CURRENT_BINARY_DIR}/packaging/99-irmv-usbcan.rules"
  @ONLY)

# The test clients of this phase are never installed.
install(TARGETS robot_runtime RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(TARGETS read_record RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
if(TARGET irmv_maintenance)
  install(TARGETS irmv_maintenance
          RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()
if(IRMV_HAS_REAL_BACKEND)
  if(TARGET controlcanfd)
    get_target_property(_irmv_controlcanfd_location controlcanfd
                        IMPORTED_LOCATION)
    if(NOT _irmv_controlcanfd_location)
      message(FATAL_ERROR "controlcanfd has no IMPORTED_LOCATION")
    endif()
    install(FILES "${_irmv_controlcanfd_location}"
            DESTINATION "${CMAKE_INSTALL_LIBDIR}")
  endif()
  if(TARGET yis_imu_driver)
    install(TARGETS yis_imu_driver serial
            LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")
  endif()
endif()
if(TARGET application)
  install(TARGETS application RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()
if(TARGET external_producer)
  install(TARGETS external_producer RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()

# The one-line entry point. It is configured rather than copied, because the
# default deployment file, the bound simulation interpreter and the compiled
# Real capability are constants of this build: a moved prefix still points at
# its own etc/irmv, and a Real build never silently starts the shipped Fake
# deployment. A development build defaults to fake/run.json; the sim and robot
# presets point at etc/irmv/run.json, which the operator provisions
# explicitly and which is not installed as a sample. The path is relative to the
# installed bin directory, so it survives copying the prefix.
if(IRMV_ENABLE_REAL_BACKEND)
  set(_irmv_default_launch_config_name "run.json")
else()
  set(_irmv_default_launch_config_name "fake/run.json")
endif()
file(
  RELATIVE_PATH _irmv_default_launch_config
  "${CMAKE_INSTALL_FULL_BINDIR}"
  "${CMAKE_INSTALL_FULL_SYSCONFDIR}/irmv/${_irmv_default_launch_config_name}"
)
# Reconfiguring a build from before the layout change must not retain the old
# built-in path. Leave custom launcher paths untouched.
foreach(_irmv_old_name IN ITEMS sdk.json deployment-sdk.json)
  file(
    RELATIVE_PATH _irmv_old_launch_config
    "${CMAKE_INSTALL_FULL_BINDIR}"
    "${CMAKE_INSTALL_FULL_SYSCONFDIR}/irmv/${_irmv_old_name}"
  )
  if(IRMV_LAUNCH_CONFIG STREQUAL _irmv_old_launch_config)
    unset(IRMV_LAUNCH_CONFIG CACHE)
  endif()
endforeach()
set(
  IRMV_LAUNCH_CONFIG "${_irmv_default_launch_config}"
  CACHE STRING
  "Default config of irmv-sdk, relative to the installed bin directory"
)
if(TARGET application)
  # The ordinary launcher is a separate install component from the packaging
  # assets below: a staging install can select irmv-launcher alone, and the
  # packaging component never pulls these Python files in with the unit. The
  # simulation launcher and its package are a third, opt-in set.
  configure_file(
    "${PROJECT_SOURCE_DIR}/tools/irmv_sdk.py"
    "${CMAKE_CURRENT_BINARY_DIR}/irmv_sdk.py"
    @ONLY
  )
  # irmv-sdk imports irmv_console at module scope, so the console module is part
  # of the launcher, not of the optional simulation package: a robot prefix
  # that leaves the simulation out still has to answer `irmv-sdk --help`.
  install(
    PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/irmv_sdk.py"
    DESTINATION "${CMAKE_INSTALL_BINDIR}"
    RENAME irmv-sdk
    COMPONENT irmv-launcher
  )
  install(
    PROGRAMS "${PROJECT_SOURCE_DIR}/tools/sdk_launch.py"
    DESTINATION "${CMAKE_INSTALL_BINDIR}"
    COMPONENT irmv-launcher
  )
  install(
    FILES "${PROJECT_SOURCE_DIR}/tools/irmv_console.py"
    DESTINATION "${CMAKE_INSTALL_BINDIR}"
    COMPONENT irmv-launcher
  )
endif()

# Deployment integration assets. They are opt-in because a development install
# must not write service managers or device rules; the robot preset enables
# them. The unit is installed unarmed for real motion on purpose.
#
# The unit starts irmv-sdk, an ordinary launcher artifact that is installed with
# the application target and in the irmv-launcher component. Packaging without
# that target would install a unit that cannot start, so the combination is
# refused instead of shipping a dead asset.
if(IRMV_INSTALL_PACKAGING AND NOT TARGET application)
  message(
    FATAL_ERROR
      "IRMV_INSTALL_PACKAGING=ON requires the application target: the service "
      "unit starts the installed irmv-sdk launcher")
endif()
# The unit is rendered at install time, not at configure time, because the two
# prefixes are not the same thing: `cmake --install --prefix P` installs a final
# tree at P, while DESTDIR stages that same tree elsewhere. A unit configured
# with the build-tree CMAKE_INSTALL_PREFIX would name a path that this install
# never writes, so it would silently point at a directory of another prefix.
# The renderer receives the install-time prefix (P, without DESTDIR) and the
# same relative/absolute directory variables GNUInstallDirs uses for the
# install rules; packaging/README.md states the rule for operators.
if(IRMV_INSTALL_PACKAGING)
  if(IRMV_HAS_REAL_BACKEND)
    configure_file("${PROJECT_SOURCE_DIR}/tools/can_netns.py"
                   "${CMAKE_CURRENT_BINARY_DIR}/irmv-can-netns" @ONLY)
    set(IRMV_INSTALL_MODE "real")
    configure_file("${PROJECT_SOURCE_DIR}/tools/irmv"
                   "${CMAKE_CURRENT_BINARY_DIR}/irmv" @ONLY)
    install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/irmv-can-netns"
                     "${CMAKE_CURRENT_BINARY_DIR}/irmv"
            DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT irmv-packaging)
  endif()
  set(_irmv_service_unit_template
      "${PROJECT_SOURCE_DIR}/packaging/systemd/irmv-sdk.service.in")
  set(_irmv_service_unit_renderer
      "${PROJECT_SOURCE_DIR}/packaging/render_unit.cmake")
  set(_irmv_service_unit_output
      "${CMAKE_CURRENT_BINARY_DIR}/packaging/irmv-sdk.service")
  install(CODE "
    string(RANDOM LENGTH 16 _irmv_unit_nonce)
    string(MD5 _irmv_unit_scope \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}\")
    set(_irmv_unit_output
        \"${_irmv_service_unit_output}.\${_irmv_unit_scope}.\${_irmv_unit_nonce}\")
    if(IS_ABSOLUTE \"${CMAKE_INSTALL_LIBDIR}\")
      set(_irmv_unit_destination
          \"${CMAKE_INSTALL_LIBDIR}/systemd/system\")
    else()
      set(_irmv_unit_destination
          \"\${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}/systemd/system\")
    endif()
    message(STATUS
      \"irmv install: rendering the service unit for prefix \${CMAKE_INSTALL_PREFIX}\")
    execute_process(
      COMMAND
        \"${CMAKE_COMMAND}\"
        \"-DIRMV_UNIT_TEMPLATE=${_irmv_service_unit_template}\"
        \"-DIRMV_UNIT_OUTPUT=\${_irmv_unit_output}\"
        \"-DIRMV_INSTALL_PREFIX=\${CMAKE_INSTALL_PREFIX}\"
        \"-DIRMV_BINDIR=${CMAKE_INSTALL_BINDIR}\"
        \"-DIRMV_SYSCONFDIR=${CMAKE_INSTALL_SYSCONFDIR}\"
        \"-DIRMV_DATADIR=${CMAKE_INSTALL_DATADIR}\"
        \"-DIRMV_STATEDIR=/var/lib/irmv\"
        \"-DIRMV_SERVICE_USER=${IRMV_SERVICE_USER}\"
        \"-DIRMV_SERVICE_GROUP=${IRMV_SERVICE_GROUP}\"
        -P \"${_irmv_service_unit_renderer}\"
      RESULT_VARIABLE _irmv_unit_result
    )
    if(NOT _irmv_unit_result EQUAL 0)
      message(FATAL_ERROR
        \"irmv install: cannot render the service unit for \${CMAKE_INSTALL_PREFIX}\")
    endif()
    file(INSTALL DESTINATION \"\${_irmv_unit_destination}\" TYPE FILE
         RENAME irmv-sdk.service FILES \"\${_irmv_unit_output}\")
    file(REMOVE \"\${_irmv_unit_output}\")
  " COMPONENT irmv-packaging)
  install(
    FILES "${CMAKE_CURRENT_BINARY_DIR}/packaging/irmv.conf"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/tmpfiles.d"
    COMPONENT irmv-packaging
  )
  install(
    FILES "${CMAKE_CURRENT_BINARY_DIR}/packaging/99-irmv-usbcan.rules"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/udev/rules.d"
    COMPONENT irmv-packaging
  )
  install(
    FILES "${PROJECT_SOURCE_DIR}/packaging/README.md"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/irmv"
    COMPONENT irmv-packaging
  )
endif()

# Keep each bundled URDF relative to its meshes. Older descriptions use
# package:// references under urdf/, newer ones use meshes/ from the root.
#
# A Fake-only build does not need the description, so an uninitialized
# submodule warns instead of failing; the install then simply omits it.
set(
  IRMV_ROBOT_DESCRIPTION_SOURCE_DIR
  "${PROJECT_SOURCE_DIR}/deps/irmv-humanoid-v3-description"
  CACHE PATH "Checkout of the pinned robot-description submodule"
)
if(IRMV_INSTALL_ROBOT_DESCRIPTION)
  set(_irmv_description_text "")
  foreach(_relative IN ITEMS urdf/irmv_v3.urdf irmv_v3.urdf irmv_v3_fixed_neck.urdf)
    set(_urdf "${IRMV_ROBOT_DESCRIPTION_SOURCE_DIR}/${_relative}")
    if(EXISTS "${_urdf}")
      file(READ "${_urdf}" _text)
      string(APPEND _irmv_description_text "\n${_text}")
      get_filename_component(_dir "${_relative}" DIRECTORY)
      install(FILES "${_urdf}"
              DESTINATION "${CMAKE_INSTALL_DATADIR}/irmv/robot_description/${_dir}")
    endif()
  endforeach()
  if(_irmv_description_text)
    string(REGEX MATCHALL "filename=\"[^\"]+\"" _irmv_description_refs
           "${_irmv_description_text}")
    list(REMOVE_DUPLICATES _irmv_description_refs)
    foreach(_irmv_description_ref IN LISTS _irmv_description_refs)
      string(REGEX REPLACE "^filename=\"(.*)\"$" "\\1" _irmv_description_mesh
             "${_irmv_description_ref}")
      string(REGEX REPLACE "^package://[^/]+/" "" _irmv_description_mesh
             "${_irmv_description_mesh}")
      if(NOT _irmv_description_mesh MATCHES "^meshes/[^/]")
        message(
          FATAL_ERROR
            "irmv: unsupported robot-description asset reference: ${_irmv_description_ref}"
        )
      endif()
      get_filename_component(_irmv_description_source
                             "${IRMV_ROBOT_DESCRIPTION_SOURCE_DIR}/${_irmv_description_mesh}"
                             ABSOLUTE)
      if(NOT EXISTS "${_irmv_description_source}")
        message(
          FATAL_ERROR
            "irmv: robot-description asset is missing: ${_irmv_description_source}"
        )
      endif()
      get_filename_component(_irmv_description_dir
                             "${_irmv_description_mesh}" DIRECTORY)
      install(
        FILES "${_irmv_description_source}"
        DESTINATION
          "${CMAKE_INSTALL_DATADIR}/irmv/robot_description/${_irmv_description_dir}"
      )
    endforeach()
  else()
    message(
      WARNING
        "irmv: robot-description submodule is not initialized at "
        "${IRMV_ROBOT_DESCRIPTION_SOURCE_DIR}; the install will omit the URDF "
        "and meshes. Run: git submodule update --init "
        "deps/irmv-humanoid-v3-description"
    )
  endif()
endif()

# The default Fake deployment is three sibling documents, because every backend
# loads the same model/instance/deployment layers. The schemas are part of the
# configuration contract, not of a test. A Real instance is deliberately not
# installed: its calibration must be measured, never guessed.
install(
  DIRECTORY "${PROJECT_SOURCE_DIR}/config/fake" "${PROJECT_SOURCE_DIR}/config/schema"
  DESTINATION "${CMAKE_INSTALL_SYSCONFDIR}/irmv"
)

# <prefix>/bin/robot_runtime resolves <prefix>/lib through this relative entry.
# Every other target keeps the plain `$ORIGIN` set at the top of this file, so no
# installed artifact carries a build or source path in its rpath.
set_target_properties(
  robot_runtime
  PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
)
# The application resolves its libraries the same way: it is built from the same
# tree, links the same pinned DDS libraries and is started from the same bin.
if(TARGET application)
  set_target_properties(
    application
    PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
  )
endif()
if(TARGET irmv_maintenance)
  set_target_properties(
    irmv_maintenance
    PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
  )
endif()
# The example producer links the same pinned DDS libraries the application does
# (its transport), so the installed binary resolves them from <prefix>/lib
# exactly like the two processes and runs from a tree that was moved away from
# its build directory. The reference-sample tool links ONNX Runtime for the same
# reason the application does, and needs the same entry.
if(TARGET external_producer)
  set_target_properties(
    external_producer
    PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
  )
endif()
if(TARGET verify_policy_sample)
  set_target_properties(
    verify_policy_sample
    PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
  )
endif()

# The installed tree has to run after being moved or copied to another machine
# and must never reference the build or source directory. Every shared library
# the runtime resolves outside the platform directories - here the pinned
# CycloneDDS C++ binding and its C runtime, which live in a private prefix - is
# installed into <prefix>/lib together with its soname symlinks. A dependency
# found system-wide is left to the system instead of being duplicated. The
# pinned dependency libraries carry no absolute rpath of their own (the C++
# binding none, the C runtime a relative $ORIGIN/../lib), and the installation
# verifies below that the installed runtime carries exactly that one relative
# entry.
#
# The scan runs on the build-tree binaries, whose rpath still resolves the
# private prefixes of the dependencies; the installed copies are only written
# afterwards. Every private dependency is named as a search directory, so the
# resolution never depends on the build rpath: the pinned CycloneDDS C++ binding
# carries no rpath of its own (its C runtime is only found through its
# directory) and the pinned ONNX Runtime lives in a prefix of its own as well.
# This is the Linux layout ($ORIGIN, ELF dependencies), which is the only
# platform this phase targets.
set(_irmv_install_executables "$<TARGET_FILE:robot_runtime>")
set(_irmv_install_directories
    "$<TARGET_FILE_DIR:CycloneDDS-CXX::ddscxx>"
    "$<TARGET_FILE_DIR:CycloneDDS::ddsc>")
if(TARGET application)
  list(APPEND _irmv_install_executables "$<TARGET_FILE:application>")
  list(APPEND _irmv_install_directories "${IRMV_ONNXRUNTIME_ROOT}/lib")
endif()
if(TARGET irmv_maintenance)
  list(APPEND _irmv_install_executables "$<TARGET_FILE:irmv_maintenance>")
endif()
if(TARGET controlcanfd)
  get_target_property(_irmv_controlcanfd_location controlcanfd
                      IMPORTED_LOCATION)
  get_filename_component(_irmv_controlcanfd_dir
                         "${_irmv_controlcanfd_location}" DIRECTORY)
  list(APPEND _irmv_install_directories "${_irmv_controlcanfd_dir}")
endif()
if(TARGET yis_imu_driver)
  list(APPEND _irmv_install_directories
       "$<TARGET_FILE_DIR:yis_imu_driver>"
       "$<TARGET_FILE_DIR:serial>")
endif()
string(REPLACE ";" "\" \"" _irmv_install_executables_arg
               "${_irmv_install_executables}")
string(REPLACE ";" "\" \"" _irmv_install_directories_arg
               "${_irmv_install_directories}")
set(_irmv_install_executables_arg "\"${_irmv_install_executables_arg}\"")
set(_irmv_install_directories_arg "\"${_irmv_install_directories_arg}\"")
install(
  CODE "
# file(INSTALL) applies $ENV{DESTDIR} to a logical destination by itself, but
# RPATH_SET and RPATH_CHECK read files that are already on disk. Those reads
# must use the physical staged path, or a full DESTDIR install would inspect
# \$ENV{DESTDIR}-less paths that this install never wrote. The two names are
# kept apart instead of being joined twice.
if(IS_ABSOLUTE \"${CMAKE_INSTALL_LIBDIR}\")
  set(_irmv_libdir \"${CMAKE_INSTALL_LIBDIR}\")
  set(_irmv_libdir_staged \"\$ENV{DESTDIR}${CMAKE_INSTALL_LIBDIR}\")
else()
  set(_irmv_libdir \"\${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}\")
  set(_irmv_libdir_staged
      \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}\")
endif()
if(IS_ABSOLUTE \"${CMAKE_INSTALL_BINDIR}\")
  set(_irmv_bindir_staged \"\$ENV{DESTDIR}${CMAKE_INSTALL_BINDIR}\")
else()
  set(_irmv_bindir_staged
      \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR}\")
endif()
foreach(_irmv_bundled IN ITEMS libyis_imu_driver.so libserial.so)
  if(EXISTS \"\${_irmv_libdir_staged}/\${_irmv_bundled}\")
    file(RPATH_SET FILE \"\${_irmv_libdir_staged}/\${_irmv_bundled}\"
         NEW_RPATH \"\$ORIGIN\")
  endif()
endforeach()
file(
  GET_RUNTIME_DEPENDENCIES
  EXECUTABLES ${_irmv_install_executables_arg}
  DIRECTORIES ${_irmv_install_directories_arg}
  RESOLVED_DEPENDENCIES_VAR _irmv_resolved
  UNRESOLVED_DEPENDENCIES_VAR _irmv_unresolved
  PRE_EXCLUDE_REGEXES
    \"^libc[.]so\" \"^libm[.]so\" \"^libdl[.]so\" \"^librt[.]so\"
    \"^libpthread[.]so\" \"^libgcc_s[.]so\" \"^libstdc[+][+]\" \"^libatomic[.]so\"
    \"^ld-linux\"
  POST_EXCLUDE_REGEXES
    \"^/lib/\" \"^/lib64/\" \"^/usr/lib/\" \"^/usr/lib64/\" \"^/usr/local/lib/\"
  POST_INCLUDE_REGEXES \"^libonnxruntime\" \"^libddsc\" \"^libcontrolcanfd\" \"^libyis_imu_driver\" \"^libserial\"
)
if(_irmv_unresolved)
  message(
    FATAL_ERROR
      \"the installed runtime would miss shared libraries: \${_irmv_unresolved}\"
  )
endif()
foreach(_irmv_library IN LISTS _irmv_resolved)
  get_filename_component(_irmv_name \"\${_irmv_library}\" NAME)
  file(
    INSTALL
    DESTINATION \"\${_irmv_libdir}\"
    TYPE SHARED_LIBRARY
    FILES \"\${_irmv_library}\"
    FOLLOW_SYMLINK_CHAIN
  )
  message(STATUS \"irmv install: bundled \${_irmv_name}\")
endforeach()

# The installed runtime and the installed application resolve their libraries
# through the relative rpath and through nothing else: an installation that
# leaked a link-path or build-tree directory into that entry fails here instead
# of producing a tree that only works next to the source it was built from.
file(
  RPATH_CHECK
  FILE \"\${_irmv_bindir_staged}/robot_runtime\"
  RPATH \"\$ORIGIN/../${CMAKE_INSTALL_LIBDIR}\"
)
if(EXISTS \"\${_irmv_bindir_staged}/irmv_maintenance\")
  file(
    RPATH_CHECK
    FILE \"\${_irmv_bindir_staged}/irmv_maintenance\"
    RPATH \"\$ORIGIN/../${CMAKE_INSTALL_LIBDIR}\"
  )
endif()
foreach(_irmv_optional_binary IN ITEMS application external_producer verify_policy_sample)
  if(EXISTS \"\${_irmv_bindir_staged}/\${_irmv_optional_binary}\")
    file(
      RPATH_CHECK
      FILE \"\${_irmv_bindir_staged}/\${_irmv_optional_binary}\"
      RPATH \"\$ORIGIN/../${CMAKE_INSTALL_LIBDIR}\"
    )
  endif()
endforeach()
"
)
