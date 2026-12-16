add_executable(benchmark_spherical_harmonics main.cpp)

target_link_libraries(benchmark_spherical_harmonics ${GEO_LIB} Qt${QT_VERSION_MAJOR}::Test)

