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
	src/uart0_log_backend.c
)
