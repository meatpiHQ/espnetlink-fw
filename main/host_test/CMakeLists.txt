# Build & run on the host:
#   idf.py --preview set-target linux && idf.py build
#   ./build/main_status_led_host_test.elf
cmake_minimum_required(VERSION 3.16)
set(COMPONENTS main)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(main_status_led_host_test)
