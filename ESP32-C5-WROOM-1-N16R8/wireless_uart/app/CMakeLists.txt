cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(wireless_uart)

target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_sources(app PRIVATE
	src/main.c
	src/app_config.c
	src/uart_bridge.c
	src/power.c
	src/power_chips.c
	src/panel.c
	src/wuart_arq.c
	src/wuart_pake.c
	src/ble_uart.c
	src/espnow_uart.c
	src/lcd_ui.c
	src/menu_ui.c
	src/switch_input.c
	src/shell_cmd.c
)
target_sources_ifdef(CONFIG_APP_OTA app PRIVATE
	src/wuart_ota.c
	src/ota_flash.c
)
