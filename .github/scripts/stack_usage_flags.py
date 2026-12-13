"""Check type consistency and collect final stack usage during the CI LTO link."""

Import("env")  # noqa: F821 - injected by SCons
env.Append(LINKFLAGS=["-fstack-usage", "-Werror=odr"])  # noqa: F821 - imported above
