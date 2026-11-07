cmake_minimum_required(VERSION 3.16)
# A throwaway probe, not a firmware: it is not one of VFO_RADIO's. See README.md.
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(vfo-usbprobe)
