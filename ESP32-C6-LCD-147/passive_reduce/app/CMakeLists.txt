cmake_minimum_required(VERSION 3.20.0)

# Automatically include local credentials if present (not tracked by Git)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/credentials.conf")
  list(APPEND EXTRA_CONF_FILE "${CMAKE_CURRENT_SOURCE_DIR}/credentials.conf")
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esp32_c6_lcd_147)

target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_sources(app PRIVATE
	src/main.c
	src/build_info.c
	src/uart0_log_backend.c
)

# Regenerate the build time and git commit on every build
find_package(Git QUIET)
set(BUILD_INFO_DIR ${CMAKE_CURRENT_BINARY_DIR}/build_info)
add_custom_target(build_info_gen
  COMMAND ${CMAKE_COMMAND} -DOUT=${BUILD_INFO_DIR}/build_info_gen.h
          -DAPP_DIR=${CMAKE_CURRENT_SOURCE_DIR} -DGIT_EXECUTABLE=${GIT_EXECUTABLE}
          -P ${CMAKE_CURRENT_SOURCE_DIR}/build_info.cmake
  BYPRODUCTS ${BUILD_INFO_DIR}/build_info_gen.h
  VERBATIM
)
target_include_directories(app PRIVATE ${BUILD_INFO_DIR})
add_dependencies(app build_info_gen)
