"""GCC emits final LTO frame sizes during linking, after inlining."""

Import("env")  # noqa: F821 - injected by SCons
env.Append(LINKFLAGS=["-fstack-usage"])  # noqa: F821 - imported above
