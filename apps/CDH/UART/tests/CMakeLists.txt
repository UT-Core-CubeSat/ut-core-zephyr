cmake_minimum_required(VERSION 3.20)
project(cdh_uart_host_tests C)

enable_testing()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Sources under test live in ../src. packet_link.c is Zephyr-free, so it builds on the host.
set(UART_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../src)

add_executable(test_packet_link
    test_packet_link.c
    ${UART_SRC}/packet_link.c
)

target_include_directories(test_packet_link PRIVATE ${UART_SRC})
target_compile_options(test_packet_link PRIVATE -Wall -Wextra -Werror)

add_test(NAME test_packet_link COMMAND test_packet_link)
