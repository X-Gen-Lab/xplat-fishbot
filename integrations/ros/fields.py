"""Generate both sides of the fixed Feedback ABI from the installed wire contract."""
import ctypes as ct
from pathlib import Path
import re
import sys

MSG = Path(__file__).resolve().parents[2] / 'ros2/src/fishbot_interfaces/msg/Feedback.msg'
TYPES = {'uint64': ('uint64_t', ct.c_uint64), 'uint32': ('uint32_t', ct.c_uint32),
         'uint8': ('uint8_t', ct.c_uint8), 'bool': ('bool', ct.c_bool),
         'float32': ('float', ct.c_float), 'float64': ('double', ct.c_double)}
ROS_TYPES = {'float32': 'float', 'float64': 'double', 'bool': 'boolean'}


def fields():
    for raw in MSG.read_text().splitlines():
        line = raw.split('#')[0].strip()
        if line:
            kind, name = line.split()
            base, suffix = re.fullmatch(r'(\w+)(\[\d+\])?', kind).groups()
            scalar, native = TYPES[base]
            yield (name, native * int(suffix[1:-1]) if suffix else native,
                   f'    {scalar} {name}{suffix or ""};', ROS_TYPES.get(base, base) + (suffix or ''))


class Sample(ct.Structure):
    _fields_ = [(name, t) for name, t, *_ in fields()]

    @classmethod
    def check(cls, feedback):
        expected = [(name, kind) for name, _, _, kind in fields()]
        if expected != list(feedback.get_fields_and_field_types().items()):
            raise RuntimeError('Rebuild fishbot_interfaces from this checkout')

    @classmethod
    def copy(cls, message):
        out = cls()
        for name, t in cls._fields_:
            value = getattr(message, name)
            setattr(out, name, t(*value) if issubclass(t, ct.Array) else value)
        return out


if __name__ == '__main__':
    lines = ['/* Generated from Feedback.msg. Local ABI, never sent on the wire. */',
             '#include <stdbool.h>', '#include <stdint.h>', 'typedef struct {',
             *(line for _, _, line, _ in fields()), '} fb_ros_feedback_t;', '']
    Path(sys.argv[1]).write_text('\n'.join(lines))
