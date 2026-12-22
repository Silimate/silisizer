set(ALL_TESTS
  tclreadline
  picorv32
)

foreach(test_name ${ALL_TESTS})
  set(test_dir ${CMAKE_CURRENT_SOURCE_DIR}/${test_name})
  add_test(
    NAME ${test_name}
    WORKING_DIRECTORY ${test_dir}
    COMMAND
      ./test
      $<TARGET_FILE:silisizer-bin>
  )
endforeach()

add_test(
  NAME retime
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/picorv32
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/picorv32/retime.tcl
)

add_test(
  NAME silisize_flags
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/test_silisize_flags.tcl
)

add_test(
  NAME resized_cells_tsv
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/test_resized_cells_tsv.tcl
)

add_test(
  NAME wns_policy
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/wns_policy
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/wns_policy/test_wns_policy.tcl
)

add_test(
  NAME all_policy
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/wns_policy
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/wns_policy/test_all_policy.tcl
)

add_test(
  NAME least_policy
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/least_policy
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/least_policy/test_least_policy.tcl
)

add_test(
  NAME sdc_name_folding
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/test_sdc_name_folding.tcl
)

add_test(
  NAME violator_window
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/test_violator_window.tcl
)

add_test(
  NAME tie_order
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tie_order
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/tie_order/test_tie_order.tcl
)

# Run the command file from a directory with spaces in its name.
set(path_spaces_script "${CMAKE_CURRENT_BINARY_DIR}/path spaces/test path spaces.tcl")
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/test_path_spaces.tcl
  "${path_spaces_script}"
  COPYONLY
)
add_test(
  NAME path_spaces
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    "${path_spaces_script}"
)

add_executable(test_buffers insert_buffers/test_buffers.cpp)
target_include_directories(test_buffers PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(test_buffers PRIVATE silisizer)
add_test(
  NAME buffers
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/insert_buffers
  COMMAND test_buffers
)

add_test(
  NAME insert_buffers
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/insert_buffers
  COMMAND
    $<TARGET_FILE:silisizer-bin>
    -exit
    ${CMAKE_CURRENT_SOURCE_DIR}/insert_buffers/test_insert_buffers.tcl
)
