cmake_minimum_required(VERSION 3.20.0)

# Host tests for common/health: runs on this computer (native_sim), not on a board.
set(BOARD native_sim/native/64)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(health_test)

# Every .c file in src/ is a test file (one suite per file). CONFIGURE_DEPENDS: new files are picked up on rebuild.
file(GLOB HEALTH_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.c)

target_sources(app PRIVATE ${HEALTH_TEST_SOURCES})
target_include_directories(app PRIVATE $ENV{ROOT})

# The common library is not linked: the test file includes common/health.c
# directly so it can reset the table between tests.
