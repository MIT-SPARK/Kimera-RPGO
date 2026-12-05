cmake_minimum_required (VERSION 3.18)
project(kimera_rpgo VERSION 2.0.0)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  # from: https://www.kitware.com//cmake-and-the-default-build-type/
  message(STATUS "Setting build type to 'Release' as none was specified.")
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
endif()

# Options
option(BUILD_SHARED_LIBS "Build shared libs" ON)
option(CMAKE_INTERPROCEDURAL_OPTIMIZATION "Enable interprocedural optimization" OFF)
option(KIMERA_RPGO_BUILD_PYTHON_BINDINGS "Build Python bindings" OFF)

if(CMAKE_INTERPROCEDURAL_OPTIMIZATION)
  include(CheckIPOSupported)
  check_ipo_supported(RESULT rpgo_ipo_supported OUTPUT rpgo_ipo_error LANGUAGES CXX)
  if(NOT rpgo_ipo_supported)
    message(FATAL_ERROR "IPO requested but unavailable: ${rpgo_ipo_error}")
  endif()
endif()

find_package(GTSAM REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(${PROJECT_NAME})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra)
endif()
target_include_directories(${PROJECT_NAME}
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC gtsam PRIVATE nlohmann_json::nlohmann_json)
if(NOT BUILD_SHARED_LIBS)
  set_property(TARGET ${PROJECT_NAME} PROPERTY POSITION_INDEPENDENT_CODE 1)
endif()

add_subdirectory(src)

include(CTest)
if (BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)
endif()

if (KIMERA_RPGO_BUILD_PYTHON_BINDINGS)
  message(STATUS "RPGO-tools Python binding will be built.")
  add_subdirectory(python)
endif()

###########################################################################
# Installation
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

add_library(kimera_rpgo::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/kimera_rpgoConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY AnyNewerVersion
)

configure_package_config_file(
  ${CMAKE_CURRENT_LIST_DIR}/cmake/kimera_rpgoConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/kimera_rpgoConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kimera_rpgo
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT kimera_rpgo-targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(
  EXPORT kimera_rpgo-targets
  FILE kimera_rpgoTargets.cmake
  NAMESPACE kimera_rpgo::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kimera_rpgo
)

install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/kimera_rpgoConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/kimera_rpgoConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kimera_rpgo
)
