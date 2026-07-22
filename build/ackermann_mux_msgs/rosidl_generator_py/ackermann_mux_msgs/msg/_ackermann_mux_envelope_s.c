// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__struct.h"
#include "ackermann_mux_msgs/msg/detail/ackermann_mux_envelope__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool ackermann_msgs__msg__ackermann_drive_stamped__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * ackermann_msgs__msg__ackermann_drive_stamped__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool unique_identifier_msgs__msg__uuid__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * unique_identifier_msgs__msg__uuid__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool unique_identifier_msgs__msg__uuid__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * unique_identifier_msgs__msg__uuid__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool builtin_interfaces__msg__time__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * builtin_interfaces__msg__time__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool ackermann_mux_msgs__msg__ackermann_mux_envelope__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[68];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("ackermann_mux_msgs.msg._ackermann_mux_envelope.AckermannMuxEnvelope", full_classname_dest, 67) == 0);
  }
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * ros_message = _ros_message;
  {  // command
    PyObject * field = PyObject_GetAttrString(_pymsg, "command");
    if (!field) {
      return false;
    }
    if (!ackermann_msgs__msg__ackermann_drive_stamped__convert_from_py(field, &ros_message->command)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // mux_instance_id
    PyObject * field = PyObject_GetAttrString(_pymsg, "mux_instance_id");
    if (!field) {
      return false;
    }
    if (!unique_identifier_msgs__msg__uuid__convert_from_py(field, &ros_message->mux_instance_id)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // watchdog_instance_id
    PyObject * field = PyObject_GetAttrString(_pymsg, "watchdog_instance_id");
    if (!field) {
      return false;
    }
    if (!unique_identifier_msgs__msg__uuid__convert_from_py(field, &ros_message->watchdog_instance_id)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // source_name
    PyObject * field = PyObject_GetAttrString(_pymsg, "source_name");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->source_name, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // source_topic
    PyObject * field = PyObject_GetAttrString(_pymsg, "source_topic");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->source_topic, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // priority
    PyObject * field = PyObject_GetAttrString(_pymsg, "priority");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->priority = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // source_sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "source_sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->source_sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // selection_sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "selection_sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->selection_sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // apply_sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "apply_sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->apply_sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // source_receive_steady_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "source_receive_steady_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->source_receive_steady_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // source_deadline_steady_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "source_deadline_steady_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->source_deadline_steady_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // selection_steady_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "selection_steady_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->selection_steady_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // apply_publish_ros_stamp
    PyObject * field = PyObject_GetAttrString(_pymsg, "apply_publish_ros_stamp");
    if (!field) {
      return false;
    }
    if (!builtin_interfaces__msg__time__convert_from_py(field, &ros_message->apply_publish_ros_stamp)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // apply_publish_steady_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "apply_publish_steady_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->apply_publish_steady_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // watchdog_stop
    PyObject * field = PyObject_GetAttrString(_pymsg, "watchdog_stop");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->watchdog_stop = (Py_True == field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * ackermann_mux_msgs__msg__ackermann_mux_envelope__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of AckermannMuxEnvelope */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("ackermann_mux_msgs.msg._ackermann_mux_envelope");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "AckermannMuxEnvelope");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  ackermann_mux_msgs__msg__AckermannMuxEnvelope * ros_message = (ackermann_mux_msgs__msg__AckermannMuxEnvelope *)raw_ros_message;
  {  // command
    PyObject * field = NULL;
    field = ackermann_msgs__msg__ackermann_drive_stamped__convert_to_py(&ros_message->command);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "command", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // mux_instance_id
    PyObject * field = NULL;
    field = unique_identifier_msgs__msg__uuid__convert_to_py(&ros_message->mux_instance_id);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "mux_instance_id", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // watchdog_instance_id
    PyObject * field = NULL;
    field = unique_identifier_msgs__msg__uuid__convert_to_py(&ros_message->watchdog_instance_id);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "watchdog_instance_id", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source_name
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->source_name.data,
      strlen(ros_message->source_name.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "source_name", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source_topic
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->source_topic.data,
      strlen(ros_message->source_topic.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "source_topic", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // priority
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->priority);
    {
      int rc = PyObject_SetAttrString(_pymessage, "priority", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source_sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->source_sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "source_sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // selection_sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->selection_sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "selection_sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // apply_sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->apply_sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "apply_sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source_receive_steady_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->source_receive_steady_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "source_receive_steady_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source_deadline_steady_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->source_deadline_steady_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "source_deadline_steady_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // selection_steady_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->selection_steady_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "selection_steady_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // apply_publish_ros_stamp
    PyObject * field = NULL;
    field = builtin_interfaces__msg__time__convert_to_py(&ros_message->apply_publish_ros_stamp);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "apply_publish_ros_stamp", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // apply_publish_steady_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->apply_publish_steady_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "apply_publish_steady_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // watchdog_stop
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->watchdog_stop ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "watchdog_stop", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
