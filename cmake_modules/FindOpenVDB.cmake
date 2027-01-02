FUNCTION(_rtabmap_find_openvdb)
  FILE(TO_CMAKE_PATH "$ENV{AMENT_PREFIX_PATH}" _rtabmap_ament_prefix_path)
  FIND_PATH(RTABMap_OpenVDB_MODULE_DIR
    NAMES FindOpenVDB.cmake
    HINTS ${_rtabmap_ament_prefix_path}
    PATH_SUFFIXES opt/openvdb_vendor/lib/cmake/OpenVDB
                  "lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/OpenVDB"
                  lib/cmake/OpenVDB)

  IF(RTABMap_OpenVDB_MODULE_DIR)
    IF(RTABMap_OpenVDB_MODULE_DIR MATCHES "opt[/\\\\]openvdb_vendor[/\\\\]lib[/\\\\]cmake[/\\\\]OpenVDB$"
       AND NOT OpenVDB_ROOT AND NOT DEFINED ENV{OpenVDB_ROOT})
      GET_FILENAME_COMPONENT(_rtabmap_vendor_prefix "${RTABMap_OpenVDB_MODULE_DIR}/../../.." ABSOLUTE)
      LIST(INSERT CMAKE_PREFIX_PATH 0 "${_rtabmap_vendor_prefix}")
    ENDIF()
    LIST(INSERT CMAKE_MODULE_PATH 0 "${RTABMap_OpenVDB_MODULE_DIR}")
    INCLUDE("${RTABMap_OpenVDB_MODULE_DIR}/FindOpenVDB.cmake")
  ELSE()
    FIND_PACKAGE(OpenVDB CONFIG QUIET)
    IF(NOT OpenVDB_FOUND)
      FIND_PATH(OpenVDB_INCLUDE_DIR NAMES openvdb/version.h)
      FIND_LIBRARY(OpenVDB_LIBRARY NAMES openvdb)
      FIND_LIBRARY(OpenVDB_Half_LIBRARY NAMES Half)
      FIND_PACKAGE(TBB QUIET CONFIG COMPONENTS tbb)
      FIND_PACKAGE(Threads QUIET)

      IF(OpenVDB_INCLUDE_DIR)
        FILE(STRINGS "${OpenVDB_INCLUDE_DIR}/openvdb/version.h" _rtabmap_openvdb_version_lines
          REGEX "^#define OPENVDB_LIBRARY_(MAJOR|MINOR|PATCH)_VERSION_NUMBER[ \t]+[0-9]+")
        FOREACH(_rtabmap_openvdb_line IN LISTS _rtabmap_openvdb_version_lines)
          IF(_rtabmap_openvdb_line MATCHES "OPENVDB_LIBRARY_(MAJOR|MINOR|PATCH)_VERSION_NUMBER[ \t]+([0-9]+)")
            SET(_rtabmap_openvdb_${CMAKE_MATCH_1} "${CMAKE_MATCH_2}")
          ENDIF()
        ENDFOREACH()
        IF(DEFINED _rtabmap_openvdb_MAJOR AND DEFINED _rtabmap_openvdb_MINOR AND DEFINED _rtabmap_openvdb_PATCH)
          SET(OpenVDB_VERSION "${_rtabmap_openvdb_MAJOR}.${_rtabmap_openvdb_MINOR}.${_rtabmap_openvdb_PATCH}")
        ENDIF()
      ENDIF()

      SET(OpenVDB_openvdb_FOUND TRUE)
      INCLUDE(FindPackageHandleStandardArgs)
      FIND_PACKAGE_HANDLE_STANDARD_ARGS(OpenVDB
        REQUIRED_VARS OpenVDB_INCLUDE_DIR OpenVDB_LIBRARY OpenVDB_Half_LIBRARY
                      TBB_FOUND Threads_FOUND
        VERSION_VAR OpenVDB_VERSION HANDLE_COMPONENTS)

      IF(OpenVDB_FOUND)
        SET(OpenVDB_INCLUDE_DIRS "${OpenVDB_INCLUDE_DIR}")
        SET(OpenVDB_LIBRARIES "${OpenVDB_LIBRARY}")
        ADD_LIBRARY(OpenVDB::openvdb UNKNOWN IMPORTED)
        SET_TARGET_PROPERTIES(OpenVDB::openvdb PROPERTIES
          IMPORTED_LOCATION "${OpenVDB_LIBRARY}"
          INTERFACE_INCLUDE_DIRECTORIES "${OpenVDB_INCLUDE_DIR}"
          INTERFACE_LINK_LIBRARIES "TBB::tbb;Threads::Threads;${OpenVDB_Half_LIBRARY}")
      ENDIF()
    ENDIF()
  ENDIF()

  GET_CMAKE_PROPERTY(_rtabmap_openvdb_variables VARIABLES)
  FOREACH(_rtabmap_openvdb_variable IN LISTS _rtabmap_openvdb_variables)
    IF(_rtabmap_openvdb_variable MATCHES "^OpenVDB_" AND
       NOT _rtabmap_openvdb_variable MATCHES "^OpenVDB_FIND_")
      SET(${_rtabmap_openvdb_variable} "${${_rtabmap_openvdb_variable}}" PARENT_SCOPE)
    ENDIF()
  ENDFOREACH()
ENDFUNCTION()

_rtabmap_find_openvdb()
