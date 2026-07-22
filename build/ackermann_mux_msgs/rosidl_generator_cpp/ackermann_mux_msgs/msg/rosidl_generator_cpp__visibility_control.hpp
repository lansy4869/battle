// generated from rosidl_generator_cpp/resource/rosidl_generator_cpp__visibility_control.hpp.in
// generated code does not contain a copyright notice

#ifndef ACKERMANN_MUX_MSGS__MSG__ROSIDL_GENERATOR_CPP__VISIBILITY_CONTROL_HPP_
#define ACKERMANN_MUX_MSGS__MSG__ROSIDL_GENERATOR_CPP__VISIBILITY_CONTROL_HPP_

#ifdef __cplusplus
extern "C"
{
#endif

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define ROSIDL_GENERATOR_CPP_EXPORT_ackermann_mux_msgs __attribute__ ((dllexport))
    #define ROSIDL_GENERATOR_CPP_IMPORT_ackermann_mux_msgs __attribute__ ((dllimport))
  #else
    #define ROSIDL_GENERATOR_CPP_EXPORT_ackermann_mux_msgs __declspec(dllexport)
    #define ROSIDL_GENERATOR_CPP_IMPORT_ackermann_mux_msgs __declspec(dllimport)
  #endif
  #ifdef ROSIDL_GENERATOR_CPP_BUILDING_DLL_ackermann_mux_msgs
    #define ROSIDL_GENERATOR_CPP_PUBLIC_ackermann_mux_msgs ROSIDL_GENERATOR_CPP_EXPORT_ackermann_mux_msgs
  #else
    #define ROSIDL_GENERATOR_CPP_PUBLIC_ackermann_mux_msgs ROSIDL_GENERATOR_CPP_IMPORT_ackermann_mux_msgs
  #endif
#else
  #define ROSIDL_GENERATOR_CPP_EXPORT_ackermann_mux_msgs __attribute__ ((visibility("default")))
  #define ROSIDL_GENERATOR_CPP_IMPORT_ackermann_mux_msgs
  #if __GNUC__ >= 4
    #define ROSIDL_GENERATOR_CPP_PUBLIC_ackermann_mux_msgs __attribute__ ((visibility("default")))
  #else
    #define ROSIDL_GENERATOR_CPP_PUBLIC_ackermann_mux_msgs
  #endif
#endif

#ifdef __cplusplus
}
#endif

#endif  // ACKERMANN_MUX_MSGS__MSG__ROSIDL_GENERATOR_CPP__VISIBILITY_CONTROL_HPP_
