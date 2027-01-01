if(NOT TARGET xr)
  cmake_minimum_required(VERSION 3.16)
  project(DMMotorProtocolTests LANGUAGES C CXX ASM)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  include(CTest)

  if(NOT DEFINED LIBXR_SOURCE_DIR OR NOT IS_DIRECTORY "${LIBXR_SOURCE_DIR}")
    message(FATAL_ERROR
      "Pass -DLIBXR_SOURCE_DIR=/path/to/LibXR to build standalone DMMotor tests.")
  endif()
  if(NOT DEFINED MOTOR_MODULE_DIR OR NOT IS_DIRECTORY "${MOTOR_MODULE_DIR}")
    message(FATAL_ERROR
      "Pass -DMOTOR_MODULE_DIR=/path/to/Motor to build standalone DMMotor tests.")
  endif()

  set(LIBXR_SYSTEM linux CACHE STRING "LibXR execution backend")
  set(LIBXR_DRIVER linux CACHE STRING "LibXR driver backend")
  set(LIBXR_PRINT_INTEGER_ENABLE_64BIT ON CACHE BOOL "")
  set(LIBXR_PRINT_FLOAT_ENABLE_DOUBLE ON CACHE BOOL "")
  set(LIBXR_PRINT_ENABLE_POINTER ON CACHE BOOL "")

  add_subdirectory("${LIBXR_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/libxr")
  set(_dmmotor_standalone ON)
endif()

add_executable(dmmotor_protocol_test dmmotor_protocol_test.cpp)
target_link_libraries(dmmotor_protocol_test PRIVATE xr)
target_compile_features(dmmotor_protocol_test PRIVATE cxx_std_20)

if(_dmmotor_standalone)
  target_include_directories(dmmotor_protocol_test
                             PRIVATE "${CMAKE_CURRENT_LIST_DIR}/.."
                                     "${MOTOR_MODULE_DIR}")
endif()

if(MSVC)
  target_compile_options(dmmotor_protocol_test PRIVATE /utf-8 /W4 /WX)
else()
  target_compile_options(dmmotor_protocol_test PRIVATE
                         -Wall -Wextra -Wpedantic -Werror)
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    # LibXR headers trigger these diagnostics under Clang -Wpedantic -Werror.
    target_compile_options(dmmotor_protocol_test PRIVATE
                           -Wno-deprecated-copy
                           -Wno-gnu-zero-variadic-macro-arguments)
  endif()
endif()

add_test(NAME dmmotor_protocol_test COMMAND dmmotor_protocol_test)
