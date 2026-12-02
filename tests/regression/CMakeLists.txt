# Regression test for the ADPCM wrapper layer (memory safety / lifecycle).
add_executable(regression test.cpp)
target_compile_options(regression PUBLIC "-g3")
target_link_libraries(regression PUBLIC codec-adpcm)
