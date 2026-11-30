cmake_minimum_required(VERSION 3.20.0)

# Host tests for common/can_proto: runs on this computer (native_sim), not on a board.
set(BOARD native_sim/native/64)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(can_proto_test)

# Every .c file in src/ is a test file (one suite per file). CONFIGURE_DEPENDS: new files are picked up on rebuild.
file(GLOB CAN_PROTO_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.c)

target_sources(app PRIVATE ${CAN_PROTO_TEST_SOURCES})
target_include_directories(app PRIVATE $ENV{ROOT})

# The code under test: the same common library the board apps link.
add_subdirectory($ENV{ROOT}/common ${CMAKE_BINARY_DIR}/common)
target_link_libraries(app PRIVATE common)
