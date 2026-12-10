cmake_minimum_required(VERSION 3.16)
project(hm11_migration VERSION 1.0.0 LANGUAGES CXX DESCRIPTION "HM-11/CC2541 BLE UART driver (C++20)")

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(HM11_BUILD_DEMO "Build the hm11-demo example" ON)

add_library(hm11 STATIC
  src/response_buffer.cpp
  src/uart.cpp
  src/driver.cpp
)
add_library(hm11::hm11 ALIAS hm11)
target_include_directories(hm11
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(hm11 PUBLIC cxx_std_20)
set_target_properties(hm11 PROPERTIES
  CXX_STANDARD 20
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF)
if(MSVC)
  target_compile_options(hm11 PRIVATE /W4 /WX)
else()
  target_compile_options(hm11 PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

if(HM11_BUILD_DEMO)
  add_subdirectory(examples/hm11-demo)
endif()

include(CTest)
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

install(TARGETS hm11 EXPORT hm11Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT hm11Targets NAMESPACE hm11:: DESTINATION lib/cmake/hm11)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/hm11Config.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/hm11Config.cmake"
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hm11)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/hm11ConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/hm11Config.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/hm11ConfigVersion.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hm11)
