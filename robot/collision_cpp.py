"""
Loads the C++ collision maths (cpp/collision.cpp) for robot/collision.py.

It is compiled with g++ the first time it's needed, and again whenever the C++
files change. The result is cpp/build/libcollision.so.
"""
import ctypes
import os
import subprocess
from ctypes import POINTER, c_double, c_int, c_void_p

CPP_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "cpp")
SOURCE = os.path.join(CPP_DIR, "collision.cpp")
HEADER = os.path.join(CPP_DIR, "collision.hpp")
LIBRARY = os.path.join(CPP_DIR, "build", "libcollision.so")

_lib = None


class Row(ctypes.Structure):
    """Same fields, in the same order, as struct Row in collision.hpp."""
    _fields_ = [("smoothed", c_double), ("baseline", c_double),
                ("tolerance", c_double), ("residual", c_double)]


def build():
    os.makedirs(os.path.dirname(LIBRARY), exist_ok=True)
    new = f"{LIBRARY}.{os.getpid()}"        # swapped in when complete, so nobody loads half a file
    # -ffp-contract=off: plain rounding at every step, so results can be compared exactly in cpp/test_collision.py
    command = ["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-ffp-contract=off",
               "-shared", "-fPIC", SOURCE, "-o", new]
    try:
        result = subprocess.run(command, capture_output=True, text=True)
    except FileNotFoundError:
        raise RuntimeError("the collision detector needs a C++ compiler: sudo apt install g++") from None
    if result.returncode:
        raise RuntimeError(f"cpp/collision.cpp didn't compile:\n{result.stderr}")
    os.replace(new, LIBRARY)


def library():
    """The compiled library, built first if it's missing or older than its source."""
    global _lib
    if _lib is None:
        newest = max(os.path.getmtime(SOURCE), os.path.getmtime(HEADER))
        if not os.path.exists(LIBRARY) or os.path.getmtime(LIBRARY) < newest:
            build()
        lib = ctypes.CDLL(LIBRARY)
        doubles = POINTER(c_double)
        for name, result, args in (
                ("learn", None, [doubles, c_int, c_int, c_int, c_int, doubles, doubles]),
                ("new", c_void_p, [c_int, c_double, c_double, c_int, c_double]),
                ("free", None, [c_void_p]),
                ("set_baseline", None, [c_void_p, c_int, doubles, doubles, c_int]),
                ("reset", None, [c_void_p]),
                ("update", c_int, [c_void_p, c_int, c_int, c_double, POINTER(Row)]),
                ("closest", c_double, [c_void_p, c_int])):
            function = getattr(lib, f"collision_{name}")
            function.restype, function.argtypes = result, args
        _lib = lib
    return _lib


def doubles(values):
    """A Python list as a C array of doubles."""
    return (c_double * len(values))(*values)
