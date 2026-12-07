# Render the systemd unit of an installed prefix.
#
# Usage (script mode, run at install time by cmake/InstallSdk.cmake):
#
#   cmake -DIRMV_UNIT_TEMPLATE=<template> \
#         -DIRMV_UNIT_OUTPUT=<rendered file> \
#         -DIRMV_INSTALL_PREFIX=<absolute prefix> \
#         -DIRMV_BINDIR=<dir> -DIRMV_SYSCONFDIR=<dir> \
#         -DIRMV_DATADIR=<dir> -DIRMV_STATEDIR=<dir> \
#         -DIRMV_SERVICE_USER=<account> -DIRMV_SERVICE_GROUP=<group> \
#         -P packaging/render_unit.cmake
#
# `IRMV_INSTALL_PREFIX` is the final prefix of the installation, which is the
# prefix given to `cmake --install --prefix`. It is deliberately not DESTDIR:
# DESTDIR stages the same final tree on another filesystem, so the unit must
# name the final location, not the staging directory.
#
# A directory variable that is absolute is used unchanged. A relative one is
# resolved against the final prefix, exactly like GNUInstallDirs does at
# configure time - but against the prefix that is actually installed, not the
# one the build tree was configured with.
#
# The renderer fails on a missing input and on a placeholder it did not
# substitute, so a unit with a build-tree or configure-time path cannot be
# installed as if it were complete.

foreach(_variable IN ITEMS
        IRMV_UNIT_TEMPLATE IRMV_UNIT_OUTPUT IRMV_INSTALL_PREFIX
        IRMV_BINDIR IRMV_SYSCONFDIR IRMV_DATADIR IRMV_STATEDIR
        IRMV_SERVICE_USER IRMV_SERVICE_GROUP)
  if(NOT DEFINED ${_variable} OR "${${_variable}}" STREQUAL "")
    message(FATAL_ERROR "render_unit.cmake: ${_variable} is required")
  endif()
endforeach()

if(NOT IS_ABSOLUTE "${IRMV_UNIT_TEMPLATE}")
  message(FATAL_ERROR
          "render_unit.cmake: IRMV_UNIT_TEMPLATE must be absolute")
endif()
if(NOT IS_ABSOLUTE "${IRMV_UNIT_OUTPUT}")
  message(FATAL_ERROR "render_unit.cmake: IRMV_UNIT_OUTPUT must be absolute")
endif()
if(NOT IS_ABSOLUTE "${IRMV_INSTALL_PREFIX}")
  message(FATAL_ERROR
          "render_unit.cmake: IRMV_INSTALL_PREFIX must be absolute")
endif()

function(_irmv_unit_directory out_value directory)
  if(IS_ABSOLUTE "${directory}")
    set(_full "${directory}")
  else()
    set(_full "${IRMV_INSTALL_PREFIX}/${directory}")
  endif()
  cmake_path(NORMAL_PATH _full)
  set(${out_value} "${_full}" PARENT_SCOPE)
endfunction()

_irmv_unit_directory(IRMV_BINDIR "${IRMV_BINDIR}")
_irmv_unit_directory(IRMV_SYSCONFDIR "${IRMV_SYSCONFDIR}")
_irmv_unit_directory(IRMV_DATADIR "${IRMV_DATADIR}")
_irmv_unit_directory(IRMV_STATEDIR "${IRMV_STATEDIR}")

# systemd splits ExecStart into words and expands % specifiers. Rather than
# guessing an escape that depends on the exact path and systemd version, the
# renderer refuses a path it cannot represent safely; the README tells the
# operator to choose such a prefix before installing.
foreach(_variable IN ITEMS
        IRMV_BINDIR IRMV_SYSCONFDIR IRMV_DATADIR IRMV_STATEDIR)
  if("${${_variable}}" MATCHES "[ \t\n%]")
    message(
      FATAL_ERROR
        "render_unit.cmake: ${_variable} \"${${_variable}}\" contains "
        "whitespace or '%'; the systemd unit cannot name it safely")
  endif()
endforeach()

get_filename_component(_output_directory "${IRMV_UNIT_OUTPUT}" DIRECTORY)
file(MAKE_DIRECTORY "${_output_directory}")
configure_file("${IRMV_UNIT_TEMPLATE}" "${IRMV_UNIT_OUTPUT}" @ONLY)

file(READ "${IRMV_UNIT_OUTPUT}" _rendered)
if(_rendered MATCHES "@[A-Za-z0-9_]+@")
  message(FATAL_ERROR
          "render_unit.cmake: the rendered unit still contains a placeholder: "
          "${CMAKE_MATCH_0}")
endif()
