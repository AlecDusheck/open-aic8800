# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026, Alec Dusheck
#
# ot-aic8800-rcp: OpenThread's RCP app on our platform (platform.c, radio.c).
cmake_minimum_required(VERSION 3.16)
project(ot-aic8800-rcp C CXX)

include(FetchContent)
FetchContent_Declare(openthread
    GIT_REPOSITORY https://github.com/openthread/openthread.git
    GIT_TAG 0ac4ff7a7c808b9b70d0c91b03a65154ec3a97a3
)

set(OT_PLATFORM external CACHE STRING "")
set(OT_PLATFORM_CONFIG openthread-core-aic8800-config.h CACHE STRING "")
set(OT_FTD OFF CACHE BOOL "")
set(OT_MTD OFF CACHE BOOL "")
set(OT_APP_CLI OFF CACHE BOOL "")
set(OT_APP_NCP OFF CACHE BOOL "")
set(OT_LOG_OUTPUT PLATFORM_DEFINED CACHE STRING "")
set(BUILD_TESTING OFF CACHE BOOL "")
set(OT_PLATFORM_LIB ot-aic8800)
FetchContent_MakeAvailable(openthread)

add_library(ot-aic8800 platform.c radio.c)
target_include_directories(ot-aic8800 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${openthread_SOURCE_DIR}/examples/platforms
)
target_compile_options(ot-aic8800 PRIVATE -Wall -Wextra -Werror)
target_link_libraries(ot-aic8800 PRIVATE openthread-platform ot-config-radio ot-config)
target_include_directories(ot-config INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

set_target_properties(ot-rcp PROPERTIES OUTPUT_NAME ot-aic8800-rcp RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
