cmake_minimum_required(VERSION 3.17)
project(trlc_dk1_rt LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Find Python and nanobind ---
find_package(Python 3.12 COMPONENTS Interpreter Development.Module REQUIRED)

# Try to find nanobind via CMake (pip-installed)
execute_process(
    COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
    OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE NB_DIR)
list(APPEND CMAKE_PREFIX_PATH "${NB_DIR}")
find_package(nanobind CONFIG REQUIRED)

# --- Find MuJoCo ---
# The pip-installed mujoco package provides headers and libraries.
# We find them via the mujoco Python package path.
execute_process(
    COMMAND "${Python_EXECUTABLE}" -c "import mujoco; import os; print(os.path.dirname(mujoco.__file__))"
    OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE MUJOCO_PKG_DIR
    RESULT_VARIABLE MUJOCO_RESULT)

if(MUJOCO_RESULT EQUAL 0 AND EXISTS "${MUJOCO_PKG_DIR}")
    # Headers are typically in the package directory or a subdirectory
    find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h
        HINTS "${MUJOCO_PKG_DIR}/include" "${MUJOCO_PKG_DIR}"
              "${MUJOCO_PKG_DIR}/../mujoco.libs/../include"
        NO_DEFAULT_PATH)

    # Also check system paths
    if(NOT MUJOCO_INCLUDE_DIR)
        find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h)
    endif()

    # Find the shared library
    find_library(MUJOCO_LIBRARY
        NAMES mujoco
        HINTS "${MUJOCO_PKG_DIR}" "${MUJOCO_PKG_DIR}/../mujoco.libs"
              "${MUJOCO_PKG_DIR}/lib"
        NO_DEFAULT_PATH)

    if(NOT MUJOCO_LIBRARY)
        # Look for the shared library in the package directory
        # Linux: libmujoco.so.X.Y.Z in mujoco/ or mujoco.libs/
        # macOS: libmujoco.X.Y.Z.dylib in mujoco/
        file(GLOB MUJOCO_LIBRARY_GLOB "${MUJOCO_PKG_DIR}/libmujoco*.so*"
                                       "${MUJOCO_PKG_DIR}/libmujoco*.dylib"
                                       "${MUJOCO_PKG_DIR}/../mujoco.libs/libmujoco*.so*")
        if(MUJOCO_LIBRARY_GLOB)
            list(GET MUJOCO_LIBRARY_GLOB 0 MUJOCO_LIBRARY)
        endif()
    endif()

    if(NOT MUJOCO_LIBRARY)
        find_library(MUJOCO_LIBRARY NAMES mujoco)
    endif()

    if(MUJOCO_INCLUDE_DIR AND MUJOCO_LIBRARY)
        message(STATUS "MuJoCo include: ${MUJOCO_INCLUDE_DIR}")
        message(STATUS "MuJoCo library: ${MUJOCO_LIBRARY}")
    else()
        message(WARNING "MuJoCo headers or library not found. Include: ${MUJOCO_INCLUDE_DIR}, Lib: ${MUJOCO_LIBRARY}")
    endif()
else()
    message(WARNING "mujoco Python package not found, trying system paths")
    find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h)
    find_library(MUJOCO_LIBRARY NAMES mujoco)
endif()

# --- Build extension module ---
nanobind_add_module(_trlc_dk1_rt
    bindings.cpp
    serial_port.cpp
    can_bus.cpp
    rt_utils.cpp
    gravity_comp.cpp
    control_loop.cpp
)

target_include_directories(_trlc_dk1_rt PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# MuJoCo
if(MUJOCO_INCLUDE_DIR)
    target_include_directories(_trlc_dk1_rt PRIVATE ${MUJOCO_INCLUDE_DIR})
endif()
if(MUJOCO_LIBRARY)
    target_link_libraries(_trlc_dk1_rt PRIVATE ${MUJOCO_LIBRARY})
endif()

# pthreads
find_package(Threads REQUIRED)
target_link_libraries(_trlc_dk1_rt PRIVATE Threads::Threads)

# Set RPATH so the extension can find libmujoco in the mujoco sibling package
if(APPLE)
    set_target_properties(_trlc_dk1_rt PROPERTIES
        INSTALL_RPATH "@loader_path/../mujoco"
        BUILD_WITH_INSTALL_RPATH TRUE
    )
else()
    set_target_properties(_trlc_dk1_rt PROPERTIES
        INSTALL_RPATH "$ORIGIN/../mujoco"
        BUILD_WITH_INSTALL_RPATH TRUE
    )
endif()

# Install the module into the Python package
install(TARGETS _trlc_dk1_rt LIBRARY DESTINATION trlc_dk1_control)

# --- Unit tests (optional) ---
option(BUILD_TESTS "Build C++ unit tests" OFF)
if(BUILD_TESTS)
    enable_testing()

    add_executable(test_dm_protocol tests/test_dm_protocol.cpp)
    target_include_directories(test_dm_protocol PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    add_test(NAME test_dm_protocol COMMAND test_dm_protocol)

    add_executable(test_perf_counters tests/test_perf_counters.cpp)
    target_include_directories(test_perf_counters PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(test_perf_counters PRIVATE Threads::Threads)
    add_test(NAME test_perf_counters COMMAND test_perf_counters)

    # No read of what the loop publishes is ever empty or torn: many readers that never pause
    # against a writer, alone (latest.h) and on the loop itself (motors in memory).
    add_executable(test_latest tests/test_latest.cpp
        serial_port.cpp can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
    target_include_directories(test_latest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MUJOCO_INCLUDE_DIR)
        target_include_directories(test_latest PRIVATE ${MUJOCO_INCLUDE_DIR})
    endif()
    if(MUJOCO_LIBRARY)
        target_link_libraries(test_latest PRIVATE ${MUJOCO_LIBRARY})
    endif()
    target_link_libraries(test_latest PRIVATE Threads::Threads)
    target_compile_options(test_latest PRIVATE -UNDEBUG)
    add_test(NAME test_latest COMMAND test_latest)
    # Its busy threads would take the processors from the tests that run on the real clock.
    set_tests_properties(test_latest PROPERTIES RUN_SERIAL TRUE)

    add_executable(test_slew tests/test_slew.cpp)
    target_include_directories(test_slew PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    add_test(NAME test_slew COMMAND test_slew)

    add_executable(test_strong_grip tests/test_strong_grip.cpp)
    target_include_directories(test_strong_grip PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_options(test_strong_grip PRIVATE -UNDEBUG)
    add_test(NAME test_strong_grip COMMAND test_strong_grip)

    # The RT loop end to end against a fake motor bus on a pty (Linux/macOS).
    add_executable(test_rt_never_blocks tests/test_rt_never_blocks.cpp
        serial_port.cpp can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
    target_include_directories(test_rt_never_blocks PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MUJOCO_INCLUDE_DIR)
        target_include_directories(test_rt_never_blocks PRIVATE ${MUJOCO_INCLUDE_DIR})
    endif()
    if(MUJOCO_LIBRARY)
        target_link_libraries(test_rt_never_blocks PRIVATE ${MUJOCO_LIBRARY})
    endif()
    target_link_libraries(test_rt_never_blocks PRIVATE Threads::Threads)
    # Asserts are the test: never compile them out.
    target_compile_options(test_rt_never_blocks PRIVATE -UNDEBUG)
    add_test(NAME test_rt_never_blocks COMMAND test_rt_never_blocks)

    # Per-cycle telemetry: decode, ring, and the loop against the same fake bus.
    add_executable(test_telemetry tests/test_telemetry.cpp
        serial_port.cpp can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
    target_include_directories(test_telemetry PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MUJOCO_INCLUDE_DIR)
        target_include_directories(test_telemetry PRIVATE ${MUJOCO_INCLUDE_DIR})
    endif()
    if(MUJOCO_LIBRARY)
        target_link_libraries(test_telemetry PRIVATE ${MUJOCO_LIBRARY})
    endif()
    target_link_libraries(test_telemetry PRIVATE Threads::Threads)
    target_compile_options(test_telemetry PRIVATE -UNDEBUG)
    add_test(NAME test_telemetry COMMAND test_telemetry)

    # What an arm can differ in (bus, motor ranges, start, gripper stops), against seven
    # motors in memory: no pty, no device.
    add_executable(test_arm_capabilities tests/test_arm_capabilities.cpp
        serial_port.cpp can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
    target_include_directories(test_arm_capabilities PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MUJOCO_INCLUDE_DIR)
        target_include_directories(test_arm_capabilities PRIVATE ${MUJOCO_INCLUDE_DIR})
    endif()
    if(MUJOCO_LIBRARY)
        target_link_libraries(test_arm_capabilities PRIVATE ${MUJOCO_LIBRARY})
    endif()
    target_link_libraries(test_arm_capabilities PRIVATE Threads::Threads)
    target_compile_options(test_arm_capabilities PRIVATE -UNDEBUG)
    add_test(NAME test_arm_capabilities COMMAND test_arm_capabilities)

    # The CAN bus and the loop on it with real CAN sockets, against the same fake motors on
    # a virtual CAN interface. Where there is none it is skipped.
    add_executable(test_can_bus tests/test_can_bus.cpp
        serial_port.cpp can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
    target_include_directories(test_can_bus PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MUJOCO_INCLUDE_DIR)
        target_include_directories(test_can_bus PRIVATE ${MUJOCO_INCLUDE_DIR})
    endif()
    if(MUJOCO_LIBRARY)
        target_link_libraries(test_can_bus PRIVATE ${MUJOCO_LIBRARY})
    endif()
    target_link_libraries(test_can_bus PRIVATE Threads::Threads)
    target_compile_options(test_can_bus PRIVATE -UNDEBUG)
    add_test(NAME test_can_bus COMMAND test_can_bus)
    # Without a virtual CAN interface it does not run: shown as skipped, never as passed.
    # It runs on the real clock, through the kernel (the 300 ms of a start, comm loss after
    # 50 cycles of 4 ms): on a machine under load it can fail without a fault in the code.
    # So it is not for a required check as it is. `ctest -LE real_clock` leaves it out.
    set_tests_properties(test_can_bus PROPERTIES SKIP_RETURN_CODE 77 LABELS "real_clock;needs_vcan")

    # What a DK1 is sent, byte for byte and at which time, against the record of the loop
    # before it learned about other arms (tests/dk1_frames.golden, from commit 190b09e).
    # The test brings its own SerialPort and clock, so serial_port.cpp is not linked.
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_executable(test_dk1_frames tests/test_dk1_frames.cpp
            can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
        target_include_directories(test_dk1_frames PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
        if(MUJOCO_INCLUDE_DIR)
            target_include_directories(test_dk1_frames PRIVATE ${MUJOCO_INCLUDE_DIR})
        endif()
        if(MUJOCO_LIBRARY)
            target_link_libraries(test_dk1_frames PRIVATE ${MUJOCO_LIBRARY})
        endif()
        target_link_libraries(test_dk1_frames PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
        target_compile_options(test_dk1_frames PRIVATE -UNDEBUG)
        add_test(NAME test_dk1_frames
            COMMAND test_dk1_frames ${CMAKE_CURRENT_SOURCE_DIR}/tests/dk1_frames.golden)
        # The same through faults (refused writes in the warm-up, damping mode, comm loss
        # after 50 cycles without a write, error resets), also against 190b09e.
        add_test(NAME test_dk1_frames_faults
            COMMAND test_dk1_frames ${CMAKE_CURRENT_SOURCE_DIR}/tests/dk1_frames_faults.golden faults)
        # A board that takes no frame for 30 cycles: here a DK1 is sent other frames than
        # from 190b09e on purpose (it goes on from the last target sent), so the record is
        # this loop's own and the test also checks that no joint gets a step over its cap.
        add_test(NAME test_dk1_frames_refused
            COMMAND test_dk1_frames ${CMAKE_CURRENT_SOURCE_DIR}/tests/dk1_frames_refused.golden refused)

        # From switching the motors on to the loop's first command, on the same virtual
        # clock: the waits of the start, and the refusal when they were too long.
        add_executable(test_start_timing tests/test_start_timing.cpp
            can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
        target_include_directories(test_start_timing PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
        if(MUJOCO_INCLUDE_DIR)
            target_include_directories(test_start_timing PRIVATE ${MUJOCO_INCLUDE_DIR})
        endif()
        if(MUJOCO_LIBRARY)
            target_link_libraries(test_start_timing PRIVATE ${MUJOCO_LIBRARY})
        endif()
        target_link_libraries(test_start_timing PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
        target_compile_options(test_start_timing PRIVATE -UNDEBUG)
        add_test(NAME test_start_timing COMMAND test_start_timing)

        # What keeps a start and a dead bus safe on an arm that names it (a joint outside
        # its range, a bus where nothing answers, an adapter that takes no frame), on the
        # same virtual clock, and that a DK1 has none of it.
        add_executable(test_arm_start_safety tests/test_arm_start_safety.cpp
            can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
        target_include_directories(test_arm_start_safety PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
        if(MUJOCO_INCLUDE_DIR)
            target_include_directories(test_arm_start_safety PRIVATE ${MUJOCO_INCLUDE_DIR})
        endif()
        if(MUJOCO_LIBRARY)
            target_link_libraries(test_arm_start_safety PRIVATE ${MUJOCO_LIBRARY})
        endif()
        target_link_libraries(test_arm_start_safety PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
        target_compile_options(test_arm_start_safety PRIVATE -UNDEBUG)
        add_test(NAME test_arm_start_safety COMMAND test_arm_start_safety)
    endif()

    # Over-torque trip on joints 1-3 with the stiff-arm-asymmetric limit, same fake bus.
    add_executable(test_torque_trip tests/test_torque_trip.cpp
        serial_port.cpp can_bus.cpp rt_utils.cpp gravity_comp.cpp control_loop.cpp)
    target_include_directories(test_torque_trip PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MUJOCO_INCLUDE_DIR)
        target_include_directories(test_torque_trip PRIVATE ${MUJOCO_INCLUDE_DIR})
    endif()
    if(MUJOCO_LIBRARY)
        target_link_libraries(test_torque_trip PRIVATE ${MUJOCO_LIBRARY})
    endif()
    target_link_libraries(test_torque_trip PRIVATE Threads::Threads)
    target_compile_options(test_torque_trip PRIVATE -UNDEBUG)
    add_test(NAME test_torque_trip COMMAND test_torque_trip)
endif()
