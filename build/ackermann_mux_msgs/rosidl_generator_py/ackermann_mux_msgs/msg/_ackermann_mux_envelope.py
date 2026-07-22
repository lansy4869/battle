# generated from rosidl_generator_py/resource/_idl.py.em
# with input from ackermann_mux_msgs:msg/AckermannMuxEnvelope.idl
# generated code does not contain a copyright notice


# Import statements for member types

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_AckermannMuxEnvelope(type):
    """Metaclass of message 'AckermannMuxEnvelope'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('ackermann_mux_msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'ackermann_mux_msgs.msg.AckermannMuxEnvelope')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__ackermann_mux_envelope
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__ackermann_mux_envelope
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__ackermann_mux_envelope
            cls._TYPE_SUPPORT = module.type_support_msg__msg__ackermann_mux_envelope
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__ackermann_mux_envelope

            from ackermann_msgs.msg import AckermannDriveStamped
            if AckermannDriveStamped.__class__._TYPE_SUPPORT is None:
                AckermannDriveStamped.__class__.__import_type_support__()

            from builtin_interfaces.msg import Time
            if Time.__class__._TYPE_SUPPORT is None:
                Time.__class__.__import_type_support__()

            from unique_identifier_msgs.msg import UUID
            if UUID.__class__._TYPE_SUPPORT is None:
                UUID.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class AckermannMuxEnvelope(metaclass=Metaclass_AckermannMuxEnvelope):
    """Message class 'AckermannMuxEnvelope'."""

    __slots__ = [
        '_command',
        '_mux_instance_id',
        '_watchdog_instance_id',
        '_source_name',
        '_source_topic',
        '_priority',
        '_source_sequence',
        '_selection_sequence',
        '_apply_sequence',
        '_source_receive_steady_ns',
        '_source_deadline_steady_ns',
        '_selection_steady_ns',
        '_apply_publish_ros_stamp',
        '_apply_publish_steady_ns',
        '_watchdog_stop',
    ]

    _fields_and_field_types = {
        'command': 'ackermann_msgs/AckermannDriveStamped',
        'mux_instance_id': 'unique_identifier_msgs/UUID',
        'watchdog_instance_id': 'unique_identifier_msgs/UUID',
        'source_name': 'string',
        'source_topic': 'string',
        'priority': 'uint8',
        'source_sequence': 'uint64',
        'selection_sequence': 'uint64',
        'apply_sequence': 'uint64',
        'source_receive_steady_ns': 'int64',
        'source_deadline_steady_ns': 'int64',
        'selection_steady_ns': 'int64',
        'apply_publish_ros_stamp': 'builtin_interfaces/Time',
        'apply_publish_steady_ns': 'int64',
        'watchdog_stop': 'boolean',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['ackermann_msgs', 'msg'], 'AckermannDriveStamped'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['unique_identifier_msgs', 'msg'], 'UUID'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['unique_identifier_msgs', 'msg'], 'UUID'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['builtin_interfaces', 'msg'], 'Time'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from ackermann_msgs.msg import AckermannDriveStamped
        self.command = kwargs.get('command', AckermannDriveStamped())
        from unique_identifier_msgs.msg import UUID
        self.mux_instance_id = kwargs.get('mux_instance_id', UUID())
        from unique_identifier_msgs.msg import UUID
        self.watchdog_instance_id = kwargs.get('watchdog_instance_id', UUID())
        self.source_name = kwargs.get('source_name', str())
        self.source_topic = kwargs.get('source_topic', str())
        self.priority = kwargs.get('priority', int())
        self.source_sequence = kwargs.get('source_sequence', int())
        self.selection_sequence = kwargs.get('selection_sequence', int())
        self.apply_sequence = kwargs.get('apply_sequence', int())
        self.source_receive_steady_ns = kwargs.get('source_receive_steady_ns', int())
        self.source_deadline_steady_ns = kwargs.get('source_deadline_steady_ns', int())
        self.selection_steady_ns = kwargs.get('selection_steady_ns', int())
        from builtin_interfaces.msg import Time
        self.apply_publish_ros_stamp = kwargs.get('apply_publish_ros_stamp', Time())
        self.apply_publish_steady_ns = kwargs.get('apply_publish_steady_ns', int())
        self.watchdog_stop = kwargs.get('watchdog_stop', bool())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.command != other.command:
            return False
        if self.mux_instance_id != other.mux_instance_id:
            return False
        if self.watchdog_instance_id != other.watchdog_instance_id:
            return False
        if self.source_name != other.source_name:
            return False
        if self.source_topic != other.source_topic:
            return False
        if self.priority != other.priority:
            return False
        if self.source_sequence != other.source_sequence:
            return False
        if self.selection_sequence != other.selection_sequence:
            return False
        if self.apply_sequence != other.apply_sequence:
            return False
        if self.source_receive_steady_ns != other.source_receive_steady_ns:
            return False
        if self.source_deadline_steady_ns != other.source_deadline_steady_ns:
            return False
        if self.selection_steady_ns != other.selection_steady_ns:
            return False
        if self.apply_publish_ros_stamp != other.apply_publish_ros_stamp:
            return False
        if self.apply_publish_steady_ns != other.apply_publish_steady_ns:
            return False
        if self.watchdog_stop != other.watchdog_stop:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @property
    def command(self):
        """Message field 'command'."""
        return self._command

    @command.setter
    def command(self, value):
        if __debug__:
            from ackermann_msgs.msg import AckermannDriveStamped
            assert \
                isinstance(value, AckermannDriveStamped), \
                "The 'command' field must be a sub message of type 'AckermannDriveStamped'"
        self._command = value

    @property
    def mux_instance_id(self):
        """Message field 'mux_instance_id'."""
        return self._mux_instance_id

    @mux_instance_id.setter
    def mux_instance_id(self, value):
        if __debug__:
            from unique_identifier_msgs.msg import UUID
            assert \
                isinstance(value, UUID), \
                "The 'mux_instance_id' field must be a sub message of type 'UUID'"
        self._mux_instance_id = value

    @property
    def watchdog_instance_id(self):
        """Message field 'watchdog_instance_id'."""
        return self._watchdog_instance_id

    @watchdog_instance_id.setter
    def watchdog_instance_id(self, value):
        if __debug__:
            from unique_identifier_msgs.msg import UUID
            assert \
                isinstance(value, UUID), \
                "The 'watchdog_instance_id' field must be a sub message of type 'UUID'"
        self._watchdog_instance_id = value

    @property
    def source_name(self):
        """Message field 'source_name'."""
        return self._source_name

    @source_name.setter
    def source_name(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'source_name' field must be of type 'str'"
        self._source_name = value

    @property
    def source_topic(self):
        """Message field 'source_topic'."""
        return self._source_topic

    @source_topic.setter
    def source_topic(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'source_topic' field must be of type 'str'"
        self._source_topic = value

    @property
    def priority(self):
        """Message field 'priority'."""
        return self._priority

    @priority.setter
    def priority(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'priority' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'priority' field must be an unsigned integer in [0, 255]"
        self._priority = value

    @property
    def source_sequence(self):
        """Message field 'source_sequence'."""
        return self._source_sequence

    @source_sequence.setter
    def source_sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'source_sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'source_sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._source_sequence = value

    @property
    def selection_sequence(self):
        """Message field 'selection_sequence'."""
        return self._selection_sequence

    @selection_sequence.setter
    def selection_sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'selection_sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'selection_sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._selection_sequence = value

    @property
    def apply_sequence(self):
        """Message field 'apply_sequence'."""
        return self._apply_sequence

    @apply_sequence.setter
    def apply_sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'apply_sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'apply_sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._apply_sequence = value

    @property
    def source_receive_steady_ns(self):
        """Message field 'source_receive_steady_ns'."""
        return self._source_receive_steady_ns

    @source_receive_steady_ns.setter
    def source_receive_steady_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'source_receive_steady_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'source_receive_steady_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._source_receive_steady_ns = value

    @property
    def source_deadline_steady_ns(self):
        """Message field 'source_deadline_steady_ns'."""
        return self._source_deadline_steady_ns

    @source_deadline_steady_ns.setter
    def source_deadline_steady_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'source_deadline_steady_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'source_deadline_steady_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._source_deadline_steady_ns = value

    @property
    def selection_steady_ns(self):
        """Message field 'selection_steady_ns'."""
        return self._selection_steady_ns

    @selection_steady_ns.setter
    def selection_steady_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'selection_steady_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'selection_steady_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._selection_steady_ns = value

    @property
    def apply_publish_ros_stamp(self):
        """Message field 'apply_publish_ros_stamp'."""
        return self._apply_publish_ros_stamp

    @apply_publish_ros_stamp.setter
    def apply_publish_ros_stamp(self, value):
        if __debug__:
            from builtin_interfaces.msg import Time
            assert \
                isinstance(value, Time), \
                "The 'apply_publish_ros_stamp' field must be a sub message of type 'Time'"
        self._apply_publish_ros_stamp = value

    @property
    def apply_publish_steady_ns(self):
        """Message field 'apply_publish_steady_ns'."""
        return self._apply_publish_steady_ns

    @apply_publish_steady_ns.setter
    def apply_publish_steady_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'apply_publish_steady_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'apply_publish_steady_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._apply_publish_steady_ns = value

    @property
    def watchdog_stop(self):
        """Message field 'watchdog_stop'."""
        return self._watchdog_stop

    @watchdog_stop.setter
    def watchdog_stop(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'watchdog_stop' field must be of type 'bool'"
        self._watchdog_stop = value
