Import("env")

# Include ARM GCC's standard headers in compile_commands.json for IntelliSense.
env.Replace(COMPILATIONDB_INCLUDE_TOOLCHAIN=True)
