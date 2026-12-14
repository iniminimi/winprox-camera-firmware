cmake_minimum_required(VERSION 3.16.0)
# Versie in esp_app_desc = korte commit (zoals de D1S). Bouw met WPX_FW_VERSION=<commit>
# als er geen git is (git archive); OTA vergelijkt deze versie met de update.
if(DEFINED ENV{WPX_FW_VERSION} AND NOT "$ENV{WPX_FW_VERSION}" STREQUAL "")
    set(PROJECT_VER "$ENV{WPX_FW_VERSION}")
else()
    execute_process(
        COMMAND git rev-parse --short=7 HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE PROJECT_VER
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    if(NOT PROJECT_VER)
        set(PROJECT_VER "onbekend")
    else()
        # Niet-gecommitte wijzigingen: "-dirty". WinProx weigert zo'n versie als update.
        execute_process(
            COMMAND git diff --quiet HEAD -- src CMakeLists.txt partitions.csv sdkconfig.xiao sdkconfig.defaults
            WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
            RESULT_VARIABLE WPX_DIRTY
            ERROR_QUIET)
        if(WPX_DIRTY)
            set(PROJECT_VER "${PROJECT_VER}-dirty")
        endif()
    endif()
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(winprox-camera)
