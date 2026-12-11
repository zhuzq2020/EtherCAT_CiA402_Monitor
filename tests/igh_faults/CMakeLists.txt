# SPDX-License-Identifier: GPL-2.0-only
cmake_minimum_required(VERSION 3.16)
project(igh_offline_faults LANGUAGES C)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(IGH_SOURCE_DIR "" CACHE PATH "Source directory of the audited IgH EtherCAT 1.6.9 snapshot")
if(NOT EXISTS "${IGH_SOURCE_DIR}/include/ecrt.h"
    OR NOT EXISTS "${IGH_SOURCE_DIR}/master/master.c")
    message(FATAL_ERROR "Set IGH_SOURCE_DIR to the audited IgH 1.6.9 source directory")
endif()

set(source_excerpts "${CMAKE_CURRENT_BINARY_DIR}/igh_source.inc")
add_custom_command(
    OUTPUT "${source_excerpts}"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/extract.py"
            "${IGH_SOURCE_DIR}" "${source_excerpts}"
    DEPENDS extract.py "${IGH_SOURCE_DIR}/include/ecrt.h"
            "${IGH_SOURCE_DIR}/master/master.c"
            "${IGH_SOURCE_DIR}/master/datagram_pair.c" "${IGH_SOURCE_DIR}/master/domain.c"
    VERBATIM)
add_custom_target(igh_fault_source DEPENDS "${source_excerpts}")

enable_testing()
foreach(clock IN ITEMS jiffies cycles)
    set(target "igh_fault_${clock}")
    add_executable("${target}" igh_fault.c)
    add_dependencies("${target}" igh_fault_source)
    target_include_directories("${target}" PRIVATE
        "${CMAKE_CURRENT_BINARY_DIR}" "${IGH_SOURCE_DIR}/include")
    if(clock STREQUAL "cycles")
        target_compile_definitions("${target}" PRIVATE EC_HAVE_CYCLES=1)
    endif()
    set_target_properties("${target}" PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED YES)
    target_compile_options("${target}" PRIVATE -Wall -Wextra -Werror)
    foreach(scenario IN ITEMS nominal wkc timeout_and_late poll_before_expiry link_restart requeue outstanding)
        add_test(NAME "igh.${clock}.${scenario}" COMMAND "${target}" "${scenario}")
    endforeach()
endforeach()
