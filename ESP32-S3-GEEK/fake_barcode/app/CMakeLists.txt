cmake_minimum_required(VERSION 3.20.0)

# Automatically include local credentials if present (not tracked by Git)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/credentials.conf")
  list(APPEND EXTRA_CONF_FILE "${CMAKE_CURRENT_SOURCE_DIR}/credentials.conf")
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(esp32s3_geek_fake_barcode)

include(${ZEPHYR_BASE}/samples/subsys/usb/common/common.cmake)

target_sources(app PRIVATE src/main.c)
