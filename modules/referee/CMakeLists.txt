# SPDX-License-Identifier: Apache-2.0

if(CONFIG_REFEREE_PROTOCOL)
  zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR})
  zephyr_library_named(referee_protocol)
  zephyr_library_sources(referee_protocol.cpp)
endif()
