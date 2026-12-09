# Minimal ESP-IDF project, only used to build the 2nd-stage bootloaders (see ../build.sh).
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(bootloader-only)
