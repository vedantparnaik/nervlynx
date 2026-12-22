"""Builds nervlynx_core_cpp against Python's stable ABI, so one wheel covers 3.10 and later."""

import sys

from setuptools import Extension, setup

if sys.platform == "win32":
  flags = ["/std:c++17", "/O2", "/EHsc"]
else:
  flags = ["-std=c++17", "-O2", "-fvisibility=hidden"]

setup(
  ext_modules=[
    Extension(
      "nervlynx_core_cpp",
      ["src/nervlynx_core_cpp.cpp"],
      define_macros=[("Py_LIMITED_API", "0x030A0000")],
      py_limited_api=True,
      extra_compile_args=flags,
      language="c++",
    )
  ],
  options={"bdist_wheel": {"py_limited_api": "cp310"}},
)
