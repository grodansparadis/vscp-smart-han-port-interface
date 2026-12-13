# VSCP P1 meter simulator (ESP32-C3)
#
# Sends HAN/P1 telegrams like a real electricity meter. See README.md.
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(p1-meter-simulator)
