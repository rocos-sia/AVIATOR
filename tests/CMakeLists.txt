aviator_add_test_executable(aviator_logging_test logging_test.cpp)
target_link_libraries(aviator_logging_test PRIVATE aviator_logging)
add_test(NAME logging COMMAND aviator_logging_test)
set_tests_properties(logging PROPERTIES TIMEOUT 15)

aviator_add_test_executable(aviator_communication_test communication_test.cpp)
target_link_libraries(aviator_communication_test PRIVATE
  aviator_transport aviator_runtime)
add_test(NAME communication COMMAND aviator_communication_test)
aviator_add_test_executable(aviator_protocol_benchmark protocol_benchmark.cpp)
set_target_properties(aviator_protocol_benchmark PROPERTIES EXCLUDE_FROM_ALL TRUE)
target_link_libraries(aviator_protocol_benchmark PRIVATE aviator_protocol)
set_tests_properties(communication PROPERTIES TIMEOUT 20)
aviator_add_test_executable(aviator_photoelectric_emergency_test photoelectric_emergency_test.cpp)
target_link_libraries(aviator_photoelectric_emergency_test PRIVATE aviator_photoelectric_emergency)
add_test(NAME photoelectric_emergency COMMAND aviator_photoelectric_emergency_test)
set_tests_properties(photoelectric_emergency PROPERTIES TIMEOUT 10)

find_package(Threads REQUIRED)
aviator_add_test_executable(aviator_bus_test bus_test.cpp)
target_link_libraries(aviator_bus_test PRIVATE aviator_transport Threads::Threads)
add_dependencies(aviator_bus_test aviator_bus)
add_test(NAME bus_process COMMAND aviator_bus_test $<TARGET_FILE:aviator_bus>)
set_tests_properties(bus_process PROPERTIES TIMEOUT 20)
add_test(NAME bus_help COMMAND aviator_bus --help)
set_tests_properties(bus_help PROPERTIES TIMEOUT 5)

aviator_add_test_executable(aviator_gateway_test gateway_test.cpp ../nodes/flight_gateway/gateway.cpp)
target_include_directories(aviator_gateway_test PRIVATE ../nodes/flight_gateway)
target_link_libraries(aviator_gateway_test PRIVATE aviator_runtime)
add_test(NAME gateway COMMAND aviator_gateway_test)
add_test(NAME gateway_help COMMAND flight_gateway --help)
add_test(NAME gateway_legacy_options COMMAND flight_gateway --device /dev/null)
set_tests_properties(gateway gateway_help PROPERTIES TIMEOUT 5)
set_tests_properties(gateway_legacy_options PROPERTIES TIMEOUT 5 WILL_FAIL TRUE)
aviator_add_test_executable(aviator_gateway_config_test gateway_config_test.cpp ../nodes/flight_gateway/config.cpp)
target_include_directories(aviator_gateway_config_test PRIVATE ../nodes/flight_gateway)
target_compile_definitions(aviator_gateway_config_test PRIVATE AVIATOR_FLIGHT_CONFIG="${PROJECT_SOURCE_DIR}/config/flight.yaml")
target_link_libraries(aviator_gateway_config_test PRIVATE aviator_service yaml-cpp)
add_test(NAME gateway_config COMMAND aviator_gateway_config_test ${PROJECT_SOURCE_DIR}/config/flight.yaml)
set_tests_properties(gateway_config PROPERTIES TIMEOUT 5)

aviator_add_test_executable(aviator_gateway_keyboard_test gateway_keyboard_test.cpp ../nodes/flight_gateway/gateway.cpp)
target_include_directories(aviator_gateway_keyboard_test PRIVATE ../nodes/flight_gateway)
target_link_libraries(aviator_gateway_keyboard_test PRIVATE aviator_runtime)
add_test(NAME gateway_keyboard COMMAND aviator_gateway_keyboard_test)
set_tests_properties(gateway_keyboard PROPERTIES TIMEOUT 5)

find_package(SDL2 REQUIRED)
find_package(Freetype REQUIRED)
aviator_add_test_executable(aviator_gateway_sdl_test gateway_sdl_test.cpp
  ../nodes/flight_gateway/sdl_input.cpp ../nodes/flight_gateway/input_help.cpp ../nodes/flight_gateway/gateway.cpp)
target_include_directories(aviator_gateway_sdl_test PRIVATE ../nodes/flight_gateway)
target_link_libraries(aviator_gateway_sdl_test PRIVATE aviator_runtime SDL2::SDL2 Freetype::Freetype)
# SDL 2.0 virtual devices cannot set names; inject names only in this test executable.
target_link_options(aviator_gateway_sdl_test PRIVATE "-Wl,--wrap=SDL_JoystickNameForIndex")
add_test(NAME gateway_sdl COMMAND aviator_gateway_sdl_test)
set_tests_properties(gateway_sdl PROPERTIES TIMEOUT 10 ENVIRONMENT "SDL_VIDEODRIVER=dummy")

aviator_add_test_executable(aviator_monitor_preview_receiver_test monitor_preview_receiver_test.cpp)
target_link_libraries(aviator_monitor_preview_receiver_test PRIVATE aviator_monitor_state)
add_test(NAME monitor_preview_receiver COMMAND aviator_monitor_preview_receiver_test
  ${PROJECT_SOURCE_DIR}/tests/fixtures/monitor_preview.jpg)
set_tests_properties(monitor_preview_receiver PROPERTIES TIMEOUT 10)

aviator_add_test_executable(aviator_monitor_config_test monitor_config_test.cpp)
target_link_libraries(aviator_monitor_config_test PRIVATE aviator_monitor_state)
add_test(NAME monitor_config COMMAND aviator_monitor_config_test)
set_tests_properties(monitor_config PROPERTIES TIMEOUT 5)

aviator_add_test_executable(aviator_monitor_system_test monitor_system_test.cpp)
target_link_libraries(aviator_monitor_system_test PRIVATE aviator_monitor_state)
add_test(NAME monitor_system COMMAND aviator_monitor_system_test)
set_tests_properties(monitor_system PROPERTIES TIMEOUT 5)

aviator_add_test_executable(aviator_monitor_test monitor_test.cpp)
target_include_directories(aviator_monitor_test PRIVATE ../nodes/aviator_monitor)
target_link_libraries(aviator_monitor_test PRIVATE aviator_monitor_state)
aviator_add_test_executable(aviator_monitor_overview_test monitor_overview_test.cpp)
target_link_libraries(aviator_monitor_overview_test PRIVATE aviator_monitor_state)
add_test(NAME monitor_overview COMMAND aviator_monitor_overview_test
  ${PROJECT_SOURCE_DIR}/tests/fixtures/monitor_preview.jpg
  ${PROJECT_SOURCE_DIR}/nodes/aviator_monitor/web ${PROJECT_SOURCE_DIR}/models)
set_tests_properties(monitor_overview PROPERTIES TIMEOUT 5)
add_test(NAME monitor_state COMMAND aviator_monitor_test)
add_test(NAME monitor_help COMMAND aviator_monitor --help)
set_tests_properties(monitor_state monitor_help PROPERTIES TIMEOUT 5)
find_package(Python3 QUIET COMPONENTS Interpreter)
aviator_add_test_executable(aviator_tts_test tts_test.cpp)
target_link_libraries(aviator_tts_test PRIVATE aviator_tts_rules)
add_test(NAME tts_rules COMMAND aviator_tts_test ${PROJECT_SOURCE_DIR}/config/tts.yaml)
add_test(NAME tts_help COMMAND aviator_tts --help)
set_tests_properties(tts_rules tts_help PROPERTIES TIMEOUT 10)
if(Python3_Interpreter_FOUND)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml"
    RESULT_VARIABLE TTS_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
  if(TTS_PYTHON_DEPS EQUAL 0)
    add_test(NAME tts_process COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tts_process_test.py $<TARGET_FILE:aviator_tts>)
    set_tests_properties(tts_process PROPERTIES TIMEOUT 30)
  endif()
endif()
if(Python3_Interpreter_FOUND AND TARGET aviator_grasp_tool_state)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import numpy, yaml, zmq"
    RESULT_VARIABLE GRASP_CALIBRATION_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
  if(GRASP_CALIBRATION_PYTHON_DEPS EQUAL 0)
    add_test(NAME grasp_tool_calibration COMMAND ${Python3_EXECUTABLE} -m unittest discover
      -s ${PROJECT_SOURCE_DIR}/tools/grasp_tool_calibration -p "test_*.py" -v)
    set_tests_properties(grasp_tool_calibration PROPERTIES TIMEOUT 60
      ENVIRONMENT "AVIATOR_GRASP_TOOL_STATE=$<TARGET_FILE:aviator_grasp_tool_state>")
    if(TARGET aviator_grasp_tool_session)
      add_test(NAME grasp_tool_session COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/tools/grasp_tool_calibration/native/test_session.py
        --binary $<TARGET_FILE:aviator_grasp_tool_session>)
      set_tests_properties(grasp_tool_session PROPERTIES TIMEOUT 30)
    endif()
  endif()
endif()
if(Python3_Interpreter_FOUND)
  add_library(aviator_monitor_slow_nvml SHARED monitor_slow_nvml.cpp)
  set_target_properties(aviator_monitor_slow_nvml PROPERTIES
    OUTPUT_NAME nvidia-ml SUFFIX .so.1
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/monitor_slow_nvml")
  target_link_libraries(aviator_monitor_slow_nvml PRIVATE Threads::Threads)
  add_test(NAME monitor_resource_latency COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/monitor_resource_latency_test.py
    $<TARGET_FILE:aviator_monitor> $<TARGET_FILE:aviator_monitor_slow_nvml>)
  set_tests_properties(monitor_resource_latency PROPERTIES TIMEOUT 15)
  add_test(NAME monitor_http COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/monitor_http_test.py
    $<TARGET_FILE:aviator_monitor> $<TARGET_FILE:aviator_monitor_test>)
  set_tests_properties(monitor_http PROPERTIES TIMEOUT 20)
endif()

aviator_add_test_executable(aviator_recording_test recording_test.cpp ../nodes/aviator_logger/logger.cpp ../nodes/aviator_logger/arm_target_recorder.cpp)
target_include_directories(aviator_recording_test PRIVATE ../nodes/aviator_logger)
target_include_directories(aviator_recording_test SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party/mcap-2.1.3/include)
target_compile_definitions(aviator_recording_test PRIVATE MCAP_COMPRESSION_NO_ZSTD MCAP_COMPRESSION_NO_LZ4)
target_link_libraries(aviator_recording_test PRIVATE aviator_recording aviator_transport aviator_runtime)
add_test(NAME recording COMMAND aviator_recording_test)
add_test(NAME logger_help COMMAND aviator_logger --help)
add_test(NAME logger_invalid_queue COMMAND aviator_logger --queue-bytes 0)
set_tests_properties(recording PROPERTIES TIMEOUT 20)
set_tests_properties(logger_help logger_invalid_queue PROPERTIES TIMEOUT 5)
set_tests_properties(logger_invalid_queue PROPERTIES WILL_FAIL TRUE)
if(Python3_Interpreter_FOUND)
  add_test(NAME logger_process COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/logger_process_test.py $<TARGET_FILE:aviator_logger>)
  set_tests_properties(logger_process PROPERTIES TIMEOUT 20)
endif()

aviator_add_test_executable(aviator_camera_recording_test camera_recording_test.cpp ../nodes/aviator_logger/logger.cpp ../nodes/aviator_logger/arm_target_recorder.cpp)
target_include_directories(aviator_camera_recording_test PRIVATE ../nodes/aviator_logger)
target_include_directories(aviator_camera_recording_test SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party/mcap-2.1.3/include)
target_compile_definitions(aviator_camera_recording_test PRIVATE MCAP_COMPRESSION_NO_ZSTD MCAP_COMPRESSION_NO_LZ4)
target_link_libraries(aviator_camera_recording_test PRIVATE aviator_recording aviator_transport aviator_runtime PkgConfig::AVIATOR_VIDEO)
add_test(NAME camera_recording COMMAND aviator_camera_recording_test ${PROJECT_SOURCE_DIR}/config/recording.yaml)
set_tests_properties(camera_recording PROPERTIES TIMEOUT 40)

if(Python3_Interpreter_FOUND)
  add_test(NAME camera_adapter COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/camera_adapter_test.py $<TARGET_FILE:aviator_camera_recording_test>
    ${PROJECT_SOURCE_DIR}/nodes/camera/recording_client.py)
  set_tests_properties(camera_adapter PROPERTIES TIMEOUT 10)
endif()

if(TARGET aviator_core_servo AND TARGET simulation)
  aviator_add_test_executable(aviator_control_nodes_test control_nodes_test.cpp
    ../nodes/flight_gateway/gateway.cpp)
  target_include_directories(aviator_control_nodes_test PRIVATE ../nodes/flight_gateway)
  # The timing regression includes a real 100 Hz trajectory publisher.
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(aviator_control_nodes_test PRIVATE $<$<CONFIG:Debug>:-O2>)
  endif()
  target_link_libraries(aviator_control_nodes_test PRIVATE aviator_motion_protocol aviator_core_control)
  add_dependencies(aviator_control_nodes_test aviator_bus aviator_core aviator_core_servo simulation)
  foreach(mode IN ITEMS flight flight_auto flight_hold)
    add_test(NAME control_nodes_${mode} COMMAND aviator_control_nodes_test
      $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_servo>
      ${PROJECT_SOURCE_DIR} ${mode})
    set_tests_properties(control_nodes_${mode} PROPERTIES TIMEOUT 190 ENVIRONMENT "LD_BIND_NOW=1")
  endforeach()
  add_test(NAME control_nodes_grasp COMMAND aviator_control_nodes_test
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core>
    ${PROJECT_SOURCE_DIR} grasp)
  set_tests_properties(control_nodes_grasp PROPERTIES TIMEOUT 190 ENVIRONMENT "LD_BIND_NOW=1")
  add_test(NAME control_nodes_watchdog COMMAND aviator_control_nodes_test
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core>
    ${PROJECT_SOURCE_DIR} watchdog)
  set_tests_properties(control_nodes_watchdog PROPERTIES TIMEOUT 190 ENVIRONMENT "LD_BIND_NOW=1")
  add_test(NAME control_nodes_service COMMAND aviator_control_nodes_test
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core>
    ${PROJECT_SOURCE_DIR} service)
  set_tests_properties(control_nodes_service PROPERTIES TIMEOUT 30 ENVIRONMENT "LD_BIND_NOW=1")
  add_test(NAME control_nodes_servo_window COMMAND aviator_control_nodes_test
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core>
    ${PROJECT_SOURCE_DIR} servo_window)
  set_tests_properties(control_nodes_servo_window PROPERTIES TIMEOUT 30 ENVIRONMENT "LD_BIND_NOW=1")
  if(Python3_Interpreter_FOUND)
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import zmq, yaml"
      RESULT_VARIABLE FSM_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
    if(FSM_PYTHON_DEPS EQUAL 0)
      foreach(startup_case IN ITEMS success default already-open already-home stuck-left stuck-right stale-right invalid-right bad-ack disabled emergency custom-tolerance flapping rs422-loss rs422-stuck)
        add_test(NAME auto_home_${startup_case} COMMAND ${Python3_EXECUTABLE}
          ${CMAKE_CURRENT_SOURCE_DIR}/auto_home_process_test.py
          $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR} ${startup_case})
        set_tests_properties(auto_home_${startup_case} PROPERTIES TIMEOUT 65)
      endforeach()
      add_test(NAME robot_state_machine_process COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR})
      set_tests_properties(robot_state_machine_process PROPERTIES TIMEOUT 220)
      add_test(NAME robot_state_machine_reenable COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed>
        ${PROJECT_SOURCE_DIR} --reenable)
      set_tests_properties(robot_state_machine_reenable PROPERTIES TIMEOUT 65)
      foreach(switching IN ITEMS enabled disabled)
        set(direct_args --direct-control)
        if(switching STREQUAL "disabled")
          list(APPEND direct_args --no-impedance-switch)
        endif()
        add_test(NAME robot_state_machine_direct_${switching} COMMAND ${Python3_EXECUTABLE}
          ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
          $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed>
          ${PROJECT_SOURCE_DIR} ${direct_args})
        set_tests_properties(robot_state_machine_direct_${switching} PROPERTIES TIMEOUT 220)
      endforeach()
      add_test(NAME robot_state_machine_direct_grasp_rejected COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed>
        ${PROJECT_SOURCE_DIR} --direct-control --grasp-empty-left)
      set_tests_properties(robot_state_machine_direct_grasp_rejected PROPERTIES TIMEOUT 220)
      foreach(grasp_case IN ITEMS contact empty-left empty-right empty-both)
        add_test(NAME robot_state_machine_grasp_${grasp_case} COMMAND ${Python3_EXECUTABLE}
          ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
          $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR}
          --grasp-${grasp_case})
        set_tests_properties(robot_state_machine_grasp_${grasp_case} PROPERTIES TIMEOUT 220)
      endforeach()
      add_test(NAME robot_state_machine_standby_interrupt COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR}
        --standby-interrupt)
      set_tests_properties(robot_state_machine_standby_interrupt PROPERTIES TIMEOUT 220)
      add_test(NAME robot_state_machine_hand_timeout COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR}
        --hand-timeout)
      set_tests_properties(robot_state_machine_hand_timeout PROPERTIES TIMEOUT 220)
      foreach(fault IN ITEMS overcurrent overtemperature latched-error unavailable persistent-error)
        add_test(NAME robot_state_machine_hand_${fault} COMMAND ${Python3_EXECUTABLE}
          ${CMAKE_CURRENT_SOURCE_DIR}/robot_state_machine_process_test.py
          $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR}
          --hand-${fault})
        set_tests_properties(robot_state_machine_hand_${fault} PROPERTIES TIMEOUT 220)
      endforeach()
      add_test(NAME managed_gateway_process COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/managed_gateway_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR}
        $<TARGET_FILE:aviator_monitor>)
      set_tests_properties(managed_gateway_process PROPERTIES TIMEOUT 300)
      add_test(NAME wheel_accuracy_process COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/wheel_accuracy_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed>
        $<TARGET_FILE:flight_gateway> ${PROJECT_SOURCE_DIR})
      set_tests_properties(wheel_accuracy_process PROPERTIES TIMEOUT 300)
      add_test(NAME wheel_sine_process COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/wheel_sine_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed>
        $<TARGET_FILE:flight_gateway> ${PROJECT_SOURCE_DIR})
      set_tests_properties(wheel_sine_process PROPERTIES TIMEOUT 180)
      add_test(NAME following_hold_process COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/following_process_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR})
      set_tests_properties(following_hold_process PROPERTIES TIMEOUT 300)
      add_test(NAME managed_idle_startup COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/managed_startup_test.py
        $<TARGET_FILE:aviator_bus> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR})
      set_tests_properties(managed_idle_startup PROPERTIES TIMEOUT 30)
    endif()
  endif()
endif()

if(TARGET aviator_robot_state_machine)
  aviator_add_test_executable(aviator_robot_state_machine_test robot_state_machine_test.cpp)
  target_link_libraries(aviator_robot_state_machine_test PRIVATE aviator_robot_state_machine)
  add_test(NAME robot_state_machine COMMAND aviator_robot_state_machine_test)
  aviator_add_test_executable(aviator_rs422_input_diagnostics_test rs422_input_diagnostics_test.cpp)
  target_include_directories(aviator_rs422_input_diagnostics_test PRIVATE ../nodes/aviator_core)
  target_link_libraries(aviator_rs422_input_diagnostics_test PRIVATE aviator_motion_protocol aviator_robot_state_machine)
  add_test(NAME rs422_input_diagnostics COMMAND aviator_rs422_input_diagnostics_test)
  add_test(NAME core_sml_demo COMMAND aviator_core_sml --demo)
  if(Python3_Interpreter_FOUND)
    add_test(NAME core_sml_cli COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/core_sml_test.py $<TARGET_FILE:aviator_core_sml>)
    set_tests_properties(core_sml_cli PROPERTIES TIMEOUT 10)
  endif()
endif()

if(TARGET aviator_core_control)
  aviator_add_test_executable(aviator_camera_grasp_input_test camera_grasp_input_test.cpp)
  target_include_directories(aviator_camera_grasp_input_test PRIVATE ../nodes/aviator_core)
  target_link_libraries(aviator_camera_grasp_input_test PRIVATE aviator_motion_protocol)
  add_test(NAME camera_grasp_input COMMAND aviator_camera_grasp_input_test)
  set_tests_properties(camera_grasp_input PROPERTIES TIMEOUT 5)
  aviator_add_test_executable(aviator_camera_wheel_input_test camera_wheel_input_test.cpp)
  target_include_directories(aviator_camera_wheel_input_test PRIVATE ../nodes/aviator_core)
  target_link_libraries(aviator_camera_wheel_input_test PRIVATE aviator_runtime)
  add_test(NAME camera_wheel_input COMMAND aviator_camera_wheel_input_test)
  if(TARGET simulation AND Python3_Interpreter_FOUND)
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml"
      RESULT_VARIABLE GRASP_CAMERA_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
  endif()
  if(TARGET simulation AND Python3_Interpreter_FOUND AND GRASP_CAMERA_PYTHON_DEPS EQUAL 0)
    aviator_add_test_executable(aviator_simulation_grasp_camera_driver simulation_grasp_camera_driver.cpp)
    target_link_libraries(aviator_simulation_grasp_camera_driver PRIVATE aviator_core_control)
    add_dependencies(aviator_simulation_grasp_camera_driver simulation aviator_bus)
    add_test(NAME simulation_grasp_camera COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/simulation_grasp_camera_test.py
      $<TARGET_FILE:aviator_simulation_grasp_camera_driver> $<TARGET_FILE:aviator_bus>
      $<TARGET_FILE:simulation> ${PROJECT_SOURCE_DIR})
    set_tests_properties(simulation_grasp_camera PROPERTIES TIMEOUT 50 ENVIRONMENT "LD_BIND_NOW=1")
  endif()
  add_test(NAME core_camera_servo_help COMMAND aviator_core_camera_servo --help)
  aviator_add_test_executable(aviator_wheel_bandwidth_test ../tools/wheel_bandwidth/test_estimate.cpp)
  target_link_libraries(aviator_wheel_bandwidth_test PRIVATE aviator_core_control)
  add_test(NAME wheel_bandwidth_estimate COMMAND aviator_wheel_bandwidth_test ${PROJECT_SOURCE_DIR})
  add_test(NAME wheel_bandwidth_help COMMAND aviator_core_wheel_bandwidth --help)
  set_tests_properties(wheel_bandwidth_estimate wheel_bandwidth_help PROPERTIES TIMEOUT 30)
  if(Python3_Interpreter_FOUND)
    execute_process(COMMAND ${Python3_EXECUTABLE} -s -c "import numpy, yaml"
      RESULT_VARIABLE WHEEL_BANDWIDTH_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
    if(WHEEL_BANDWIDTH_PYTHON_DEPS EQUAL 0)
      add_test(NAME wheel_bandwidth_analysis COMMAND ${Python3_EXECUTABLE} -s -m unittest discover
        -s ${PROJECT_SOURCE_DIR}/tools/wheel_bandwidth -p test_analysis.py)
      set_tests_properties(wheel_bandwidth_analysis PROPERTIES TIMEOUT 15)
      add_test(NAME wheel_sine_analysis COMMAND ${Python3_EXECUTABLE} -s -m unittest discover
        -s ${PROJECT_SOURCE_DIR}/tools/wheel_sine -p test_engine.py)
      set_tests_properties(wheel_sine_analysis PROPERTIES TIMEOUT 15)
    endif()
  endif()
  set_tests_properties(camera_wheel_input core_camera_servo_help PROPERTIES TIMEOUT 5)
  aviator_add_test_executable(aviator_managed_test aviator_managed_test.cpp)
  target_link_libraries(aviator_managed_test PRIVATE aviator_core_control)
  add_test(NAME aviator_managed_api COMMAND aviator_managed_test)
  set_tests_properties(aviator_managed_api PROPERTIES TIMEOUT 10)
  aviator_add_test_executable(aviator_kinematics_fk_test kinematics_fk_test.cpp)
  target_link_libraries(aviator_kinematics_fk_test PRIVATE aviator_core_control)
  add_test(NAME kinematics_fk COMMAND aviator_kinematics_fk_test ${PROJECT_SOURCE_DIR})
  set_tests_properties(kinematics_fk PROPERTIES TIMEOUT 20)
  aviator_add_test_executable(aviator_servo_planner_test servo_planner_test.cpp)
  target_link_libraries(aviator_servo_planner_test PRIVATE aviator_core_control aviator_device_server ruckig::ruckig)
  add_test(NAME servo_planner COMMAND aviator_servo_planner_test ${PROJECT_SOURCE_DIR})
  set_tests_properties(servo_planner PROPERTIES TIMEOUT 60)
  add_test(NAME servo_fault_code COMMAND aviator_servo_planner_test ${PROJECT_SOURCE_DIR} --fault-code-only)
  set_tests_properties(servo_fault_code PROPERTIES TIMEOUT 10)
  aviator_add_test_executable(aviator_rokae_impedance_hold_test rokae_impedance_hold_test.cpp
    ../nodes/manipulator/DataLink_rokae.cpp)
  target_include_directories(aviator_rokae_impedance_hold_test PRIVATE ../nodes/manipulator)
  target_link_libraries(aviator_rokae_impedance_hold_test PRIVATE aviator_core_control ruckig::ruckig)
  add_test(NAME rokae_impedance_hold COMMAND aviator_rokae_impedance_hold_test
    ${PROJECT_SOURCE_DIR}/models/urdf/aviator.urdf)
  set_tests_properties(rokae_impedance_hold PROPERTIES TIMEOUT 20)
  aviator_add_test_executable(aviator_servo_buffer_test servo_buffer_test.cpp)
  target_link_libraries(aviator_servo_buffer_test PRIVATE aviator_core_control)
  add_test(NAME servo_buffer COMMAND aviator_servo_buffer_test)
  set_tests_properties(servo_buffer PROPERTIES TIMEOUT 15)
  aviator_add_test_executable(aviator_grasp_tools_test grasp_tools_test.cpp)
  target_link_libraries(aviator_grasp_tools_test PRIVATE aviator_core_control)
  if(TARGET aviator_simulation_device)
    target_link_libraries(aviator_grasp_tools_test PRIVATE aviator_simulation_device)
  endif()
  add_test(NAME grasp_tools COMMAND aviator_grasp_tools_test ${PROJECT_SOURCE_DIR})
  set_tests_properties(grasp_tools PROPERTIES TIMEOUT 20)
  aviator_add_test_executable(aviator_motion_protocol_test motion_protocol_test.cpp)
  target_link_libraries(aviator_motion_protocol_test PRIVATE aviator_motion_protocol)
  add_test(NAME motion_protocol COMMAND aviator_motion_protocol_test)
endif()

aviator_add_test_executable(aviator_service_test service_test.cpp
  ../nodes/flight_gateway/gateway.cpp ../nodes/aviator_logger/logger.cpp ../nodes/aviator_logger/arm_target_recorder.cpp)
target_include_directories(aviator_service_test PRIVATE ../nodes/flight_gateway ../nodes/aviator_logger)
target_include_directories(aviator_service_test SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party/mcap-2.1.3/include)
target_compile_definitions(aviator_service_test PRIVATE MCAP_COMPRESSION_NO_ZSTD MCAP_COMPRESSION_NO_LZ4)
target_link_libraries(aviator_service_test PRIVATE aviator_service aviator_recording)
add_test(NAME service COMMAND aviator_service_test)
set_tests_properties(service PROPERTIES TIMEOUT 15)

if(TARGET aviator_core_control)
  aviator_add_test_executable(aviator_core_hand_test core_hand_test.cpp)
  target_link_libraries(aviator_core_hand_test PRIVATE aviator_core_control)
  add_test(NAME core_hand COMMAND aviator_core_hand_test)
  aviator_add_test_executable(aviator_grasp_verification_test grasp_verification_test.cpp)
  target_link_libraries(aviator_grasp_verification_test PRIVATE aviator_core_control)
  add_test(NAME grasp_verification COMMAND aviator_grasp_verification_test)
  aviator_add_test_executable(aviator_core_hand_link_driver core_hand_link_driver.cpp)
  target_link_libraries(aviator_core_hand_link_driver PRIVATE aviator_core_control)
  if(Python3_Interpreter_FOUND AND FSM_PYTHON_DEPS EQUAL 0)
    add_test(NAME core_hand_process COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/core_hand_process_test.py
      $<TARGET_FILE:aviator_core_hand_link_driver> $<TARGET_FILE:aviator_bus>)
    set_tests_properties(core_hand_process PROPERTIES TIMEOUT 120)
    add_test(NAME core_fake_rh56ftp_process COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/core_hand_process_test.py
      $<TARGET_FILE:aviator_core_hand_link_driver> $<TARGET_FILE:aviator_bus>
      ${PROJECT_SOURCE_DIR}/nodes/rh56ftp_hand/fake_rh56ftp_hand.py)
    set_tests_properties(core_fake_rh56ftp_process PROPERTIES TIMEOUT 30)
  endif()
endif()

aviator_add_test_executable(aviator_arm_target_recorder_test arm_target_recorder_test.cpp
  ../nodes/aviator_logger/logger.cpp ../nodes/aviator_logger/arm_target_recorder.cpp)
target_include_directories(aviator_arm_target_recorder_test PRIVATE ../nodes/aviator_logger)
target_include_directories(aviator_arm_target_recorder_test SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party/mcap-2.1.3/include)
target_compile_definitions(aviator_arm_target_recorder_test PRIVATE MCAP_COMPRESSION_NO_ZSTD MCAP_COMPRESSION_NO_LZ4)
target_link_libraries(aviator_arm_target_recorder_test PRIVATE aviator_recording aviator_transport aviator_runtime Threads::Threads)
add_test(NAME arm_target_recorder COMMAND aviator_arm_target_recorder_test)
set_tests_properties(arm_target_recorder PROPERTIES TIMEOUT 20)

if(TARGET aviator_core_control AND Python3_Interpreter_FOUND AND FSM_PYTHON_DEPS EQUAL 0)
  aviator_add_test_executable(aviator_impedance_lifecycle_driver impedance_lifecycle_driver.cpp)
  target_link_libraries(aviator_impedance_lifecycle_driver PRIVATE aviator_core_control aviator_device_server)
  add_test(NAME photoelectric_emergency_process COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/photoelectric_emergency_process_test.py
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:aviator_impedance_lifecycle_driver>
    $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR})
  set_tests_properties(photoelectric_emergency_process PROPERTIES TIMEOUT 60)
  add_test(NAME impedance_lifecycle COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/impedance_lifecycle_test.py
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:aviator_impedance_lifecycle_driver> ${PROJECT_SOURCE_DIR})
  set_tests_properties(impedance_lifecycle PROPERTIES TIMEOUT 70)
endif()

aviator_add_test_executable(aviator_impedance_settling_test impedance_settling_test.cpp)
target_include_directories(aviator_impedance_settling_test PRIVATE ../nodes/manipulator)
add_test(NAME impedance_settling COMMAND aviator_impedance_settling_test)
set_tests_properties(impedance_settling PROPERTIES TIMEOUT 5)

aviator_add_test_executable(aviator_command_pacer_test command_pacer_test.cpp)
target_include_directories(aviator_command_pacer_test PRIVATE ../nodes/manipulator)
target_link_libraries(aviator_command_pacer_test PRIVATE Threads::Threads)
add_test(NAME command_pacer COMMAND aviator_command_pacer_test)
set_tests_properties(command_pacer PROPERTIES TIMEOUT 5)

aviator_add_test_executable(aviator_target_trace_test target_trace_test.cpp)
target_include_directories(aviator_target_trace_test PRIVATE ../nodes/manipulator)
target_link_libraries(aviator_target_trace_test PRIVATE Threads::Threads)
add_test(NAME target_trace COMMAND aviator_target_trace_test)
set_tests_properties(target_trace PROPERTIES TIMEOUT 15)

if(TARGET aviator_grasp_tool_session)
  aviator_add_test_executable(aviator_calibration_sdk_test
    ../tools/grasp_tool_calibration/native/test_rokae_session.cpp
    ../tools/grasp_tool_calibration/native/rokae_session.cpp)
  target_include_directories(aviator_calibration_sdk_test PRIVATE
    ../tools/grasp_tool_calibration/native/test_sdk)
  target_link_libraries(aviator_calibration_sdk_test PRIVATE Threads::Threads)
  add_test(NAME calibration_sdk COMMAND aviator_calibration_sdk_test)
  set_tests_properties(calibration_sdk PROPERTIES TIMEOUT 10)
  aviator_add_test_executable(aviator_calibration_hand_test
    ../tools/grasp_tool_calibration/native/test_calibration_hand.cpp
    ../tools/grasp_tool_calibration/native/calibration_hand.cpp)
  target_link_libraries(aviator_calibration_hand_test PRIVATE aviator_hand_runtime)
  add_test(NAME calibration_hand COMMAND aviator_calibration_hand_test)
  set_tests_properties(calibration_hand PROPERTIES TIMEOUT 20)
endif()

if(TARGET aviator_hand_runtime)
  aviator_add_test_executable(aviator_manipulator_hand_test manipulator_hand_test.cpp)
  target_link_libraries(aviator_manipulator_hand_test PRIVATE aviator_hand_runtime)
  add_test(NAME manipulator_hand COMMAND aviator_manipulator_hand_test)
  set_tests_properties(manipulator_hand PROPERTIES TIMEOUT 20)
  if(TARGET aviator_core_control)
    aviator_add_test_executable(aviator_hand_stream_test hand_stream_test.cpp)
    target_link_libraries(aviator_hand_stream_test PRIVATE aviator_hand_runtime aviator_core_control)
    add_test(NAME hand_stream COMMAND aviator_hand_stream_test)
    set_tests_properties(hand_stream PROPERTIES TIMEOUT 15)
  endif()
  aviator_add_test_executable(aviator_manipulator_hand_driver manipulator_hand_driver.cpp)
  target_link_libraries(aviator_manipulator_hand_driver PRIVATE aviator_hand_runtime)
  if(Python3_Interpreter_FOUND AND TARGET aviator_core_hand_link_driver)
    add_test(NAME manipulator_hand_process COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/core_hand_process_test.py
      $<TARGET_FILE:aviator_core_hand_link_driver> $<TARGET_FILE:aviator_bus>
      $<TARGET_FILE:aviator_manipulator_hand_driver>)
    set_tests_properties(manipulator_hand_process PROPERTIES TIMEOUT 90)
  endif()
endif()
if(Python3_Interpreter_FOUND)
  add_test(NAME scripts COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts_test.py)
  set_tests_properties(scripts PROPERTIES TIMEOUT 90)
  add_test(NAME hand_ip_config COMMAND ${Python3_EXECUTABLE} -B -m unittest discover
    -s ${PROJECT_SOURCE_DIR}/tools/hand_ip_config -p "test_*.py" -v)
  set_tests_properties(hand_ip_config PROPERTIES TIMEOUT 30)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml"
    RESULT_VARIABLE RS422_LOSS_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
  if(RS422_LOSS_PYTHON_DEPS EQUAL 0)
    add_test(NAME rs422_loss COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/rs422_loss_test.py)
    set_tests_properties(rs422_loss PROPERTIES TIMEOUT 30)
  endif()
  add_test(NAME get_home COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/get_home_test.py)
  set_tests_properties(get_home PROPERTIES TIMEOUT 30)
  add_test(NAME get_home_ui COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/get_home_ui_test.py)
  set_tests_properties(get_home_ui PROPERTIES TIMEOUT 60)
  if(TARGET aviator_grasp_tool_session)
    set_tests_properties(get_home_ui PROPERTIES
      ENVIRONMENT "AVIATOR_GRASP_TOOL_SESSION=$<TARGET_FILE:aviator_grasp_tool_session>")
  endif()
  add_test(NAME launcher COMMAND ${Python3_EXECUTABLE} -B -m unittest discover
    -s ${PROJECT_SOURCE_DIR}/tools/aviator_launcher/tests -v)
  set_tests_properties(launcher PROPERTIES TIMEOUT 60)
endif()

if(TARGET xCoreSDK_hand AND TARGET aviator_core_hand_link_driver AND Python3_Interpreter_FOUND)
  add_test(NAME xcore_hand_process COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/core_hand_process_test.py
    $<TARGET_FILE:aviator_core_hand_link_driver> $<TARGET_FILE:aviator_bus>
    $<TARGET_FILE:xCoreSDK_hand>)
  set_tests_properties(xcore_hand_process PROPERTIES TIMEOUT 90)
endif()

aviator_add_test_executable(aviator_rs422_test rs422_test.cpp)
target_link_libraries(aviator_rs422_test PRIVATE aviator_rs422)
add_test(NAME rs422 COMMAND aviator_rs422_test)
aviator_add_test_executable(aviator_rs422_serial_test rs422_serial_test.cpp)
target_link_libraries(aviator_rs422_serial_test PRIVATE aviator_rs422)
target_link_options(aviator_rs422_serial_test PRIVATE "-Wl,--wrap=tcsetattr")
add_test(NAME rs422_serial COMMAND aviator_rs422_serial_test)
set_tests_properties(rs422 PROPERTIES TIMEOUT 10)
if(Python3_Interpreter_FOUND)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml, zmq"
    RESULT_VARIABLE RS422_PYTHON_DEPS OUTPUT_QUIET ERROR_QUIET)
  if(RS422_PYTHON_DEPS EQUAL 0)
    add_test(NAME rs422_process COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/rs422_process_test.py $<TARGET_FILE:flight_gateway> ${PROJECT_SOURCE_DIR})
    set_tests_properties(rs422_process PROPERTIES TIMEOUT 35)
    foreach(batch_size 2 3)
      add_test(NAME rs422_process_batch_${batch_size} COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/rs422_process_test.py $<TARGET_FILE:flight_gateway>
        ${PROJECT_SOURCE_DIR} ${batch_size})
      set_tests_properties(rs422_process_batch_${batch_size} PROPERTIES TIMEOUT 35)
    endforeach()
  endif()
endif()
aviator_add_test_executable(aviator_rs422_simulator_driver rs422_simulator_driver.cpp
  ../nodes/flight_gateway/rs422_runtime.cpp ../nodes/flight_gateway/release_identity.cpp
  ../nodes/flight_gateway/config.cpp ../nodes/flight_gateway/gateway.cpp
  ../nodes/flight_gateway/sdl_input.cpp ../nodes/flight_gateway/input_help.cpp)
target_link_libraries(aviator_rs422_simulator_driver PRIVATE aviator_rs422 aviator_service SDL2::SDL2 Freetype::Freetype yaml-cpp)
target_compile_definitions(aviator_rs422_simulator_driver PRIVATE
  AVIATOR_FLIGHT_CONFIG="${PROJECT_SOURCE_DIR}/config/flight.yaml"
  AVIATOR_RELEASE_TOOL="${PROJECT_SOURCE_DIR}/scripts/aviator_release.py")
if(Python3_Interpreter_FOUND AND RS422_PYTHON_DEPS EQUAL 0)
  add_test(NAME rs422_simulator COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/rs422_simulator_test.py $<TARGET_FILE:aviator_rs422_simulator_driver> ${PROJECT_SOURCE_DIR})
  set_tests_properties(rs422_simulator PROPERTIES TIMEOUT 15)
endif()

if(TARGET aviator_core_managed AND TARGET simulation AND Python3_Interpreter_FOUND AND FSM_PYTHON_DEPS EQUAL 0)
  add_test(NAME managed_flight_process COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/managed_gateway_process_test.py
    $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR})
  set_tests_properties(managed_flight_process PROPERTIES TIMEOUT 300 ENVIRONMENT "AVIATOR_TEST_FLIGHT_SOURCE=FLIGHT")
  foreach(loss_phase IN ITEMS startup startup-silent READY HOMING STANDBY GRASPING FOLLOWING RELEASING)
    add_test(NAME managed_rs422_loss_${loss_phase} COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/managed_gateway_process_test.py
      $<TARGET_FILE:aviator_bus> $<TARGET_FILE:simulation> $<TARGET_FILE:aviator_core_managed> ${PROJECT_SOURCE_DIR})
    set_tests_properties(managed_rs422_loss_${loss_phase} PROPERTIES TIMEOUT 220
      ENVIRONMENT "AVIATOR_TEST_FLIGHT_SOURCE=FLIGHT;AVIATOR_TEST_RS422_LOSS_PHASE=${loss_phase}")
  endforeach()
endif()

if(Python3_Interpreter_FOUND)
  add_test(NAME deployment_invariants COMMAND ${Python3_EXECUTABLE}
    ${PROJECT_SOURCE_DIR}/tests/deploy_test.py)
  add_test(NAME evaluate_collector COMMAND ${Python3_EXECUTABLE} -B
    ${PROJECT_SOURCE_DIR}/tests/evaluate_test.py)
  add_test(NAME evaluate_deployment COMMAND ${Python3_EXECUTABLE} -B
    ${PROJECT_SOURCE_DIR}/tests/evaluate_deploy_test.py)
  set_tests_properties(evaluate_collector evaluate_deployment PROPERTIES TIMEOUT 60)
  add_test(NAME remote_launcher COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${PROJECT_SOURCE_DIR}/tools/remote_launcher/tests -v)
  set_tests_properties(remote_launcher PROPERTIES TIMEOUT 90)
endif()
