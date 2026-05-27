#
# Copyright (c) 2018 Nordic Semiconductor
#
# SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
#
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(vl53_test)

# NORDIC SDK APP START
target_sources(app PRIVATE
  src/main.c
  src/vl53l0x_sensor.c
)
# NORDIC SDK APP END
