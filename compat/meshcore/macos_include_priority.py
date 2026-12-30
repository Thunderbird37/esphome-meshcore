"""PlatformIO compatibility for MeshCore on case-insensitive macOS volumes."""
import os
import sys

Import("env")

if sys.platform == "darwin":
    # Put the MeshCore C++ headers before framework CPPPATH entries. Do not
    # reorder C includes: libsodium's C sources need their own utils.h.
    lib_dir = env.subst(os.path.join("$PROJECT_LIBDEPS_DIR", "$PIOENV"))
    meshcore_src = os.path.join(lib_dir, "MeshCore", "src")
    env.Prepend(CXXFLAGS=["-I" + meshcore_src])
