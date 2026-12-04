cmake_minimum_required(VERSION 3.20.0)

set(BOARD ut_core)

# BENCH/TEST ONLY. Builds the unmodified flight CDH sources plus the UART link, so none of the
# UART code is ever part of apps/CDH.
#
# Reuse the flight CDH configuration, then layer this app's additions on top (later file wins).
# Setting CONF_FILE replaces Zephyr's default lookup of this directory's prj.conf, so both are
# listed explicitly.
set(CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/../prj.conf ${CMAKE_CURRENT_LIST_DIR}/prj.conf)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cdh_uart)

# apps/CDH/src/main.c is deliberately NOT listed: src/main.c #includes it. Listing both
# would define every symbol twice.
target_sources(app PRIVATE
    src/main.c
    src/packet_link.c
    $ENV{ROOT}/common/can_proto.c
)
target_include_directories(app PRIVATE
    src
    ${CMAKE_CURRENT_LIST_DIR}/../src # board_config.h and main.c from the flight CDH app
    $ENV{ROOT}
)

add_subdirectory($ENV{ROOT}/common ${CMAKE_BINARY_DIR}/common)
target_link_libraries(app PRIVATE common)

# Tap CDH's CAN receive path without editing flight code: calls to can_decode() in the flight
# main.c go to __wrap_can_decode() in src/main.c, which copies the frame and then calls the real one.
zephyr_ld_options(-Wl,--wrap=can_decode)
