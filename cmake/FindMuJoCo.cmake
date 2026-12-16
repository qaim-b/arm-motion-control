# FindMuJoCo: locate a binary MuJoCo release (the 4.1.0 tarball ships no CMake config).
#
# Search order: MUJOCO_DIR (CMake or environment variable), then /opt/mujoco.
# Provides the imported target MuJoCo::mujoco and MuJoCo_VERSION.

find_path(MuJoCo_INCLUDE_DIR
  NAMES mujoco/mujoco.h
  HINTS ${MUJOCO_DIR} $ENV{MUJOCO_DIR} /opt/mujoco
  PATH_SUFFIXES include)

find_library(MuJoCo_LIBRARY
  NAMES mujoco
  HINTS ${MUJOCO_DIR} $ENV{MUJOCO_DIR} /opt/mujoco
  PATH_SUFFIXES lib)

if(MuJoCo_INCLUDE_DIR AND EXISTS "${MuJoCo_INCLUDE_DIR}/mujoco/mujoco.h")
  file(STRINGS "${MuJoCo_INCLUDE_DIR}/mujoco/mujoco.h" _mj_version_line
    REGEX "^#define mjVERSION_HEADER [0-9]+")
  string(REGEX REPLACE "^#define mjVERSION_HEADER ([0-9]+).*" "\\1" _mj_version_int
    "${_mj_version_line}")
  if(_mj_version_int)
    math(EXPR _mj_major "${_mj_version_int} / 1000000")
    math(EXPR _mj_minor "(${_mj_version_int} / 1000) % 1000")
    math(EXPR _mj_patch "${_mj_version_int} % 1000")
    set(MuJoCo_VERSION "${_mj_major}.${_mj_minor}.${_mj_patch}")
  endif()
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(MuJoCo
  REQUIRED_VARS MuJoCo_LIBRARY MuJoCo_INCLUDE_DIR
  VERSION_VAR MuJoCo_VERSION)

if(MuJoCo_FOUND AND NOT TARGET MuJoCo::mujoco)
  add_library(MuJoCo::mujoco SHARED IMPORTED)
  set_target_properties(MuJoCo::mujoco PROPERTIES
    IMPORTED_LOCATION "${MuJoCo_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MuJoCo_INCLUDE_DIR}")
endif()

mark_as_advanced(MuJoCo_INCLUDE_DIR MuJoCo_LIBRARY)
