cmake_minimum_required(VERSION 3.16)
project(gimbal_id_bench_host_test LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_EXTENSIONS OFF)
enable_testing()
option(GIMBAL_ID_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

set(PROJECT_DIR "${CMAKE_CURRENT_LIST_DIR}/../..")
set(PRBS_DIR "${PROJECT_DIR}/algorithm/prbs_isid")

add_executable(test_gimbal_id_bench
    test_adapter.cpp
    ${PROJECT_DIR}/thread/gimbal/gimbal_id_bench.cpp
    ${PRBS_DIR}/src/prbs_excitation.c
    ${PRBS_DIR}/src/nonparametric_id.c
    ${PRBS_DIR}/src/parametric_isid.c
    ${PRBS_DIR}/src/prbs_isid.c
)
target_include_directories(test_gimbal_id_bench PRIVATE
    ${PROJECT_DIR}/thread/gimbal
    ${PRBS_DIR}/include
)
target_compile_options(test_gimbal_id_bench PRIVATE
    -Wall -Wextra -Wpedantic -Werror -UNDEBUG
    -fno-fast-math -fno-finite-math-only
)
if(GIMBAL_ID_SANITIZERS)
    target_compile_options(test_gimbal_id_bench PRIVATE
        -fsanitize=address,undefined -fno-omit-frame-pointer
    )
    target_link_options(test_gimbal_id_bench PRIVATE
        -fsanitize=address,undefined
    )
endif()
target_link_libraries(test_gimbal_id_bench PRIVATE m)

add_test(NAME gimbal_id_bench COMMAND test_gimbal_id_bench)
