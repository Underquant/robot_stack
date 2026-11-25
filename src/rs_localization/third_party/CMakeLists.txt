find_package(Eigen3 REQUIRED)
list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}")
find_package(flann REQUIRED)
find_library(LZ4_LIBRARY lz4 REQUIRED)

file(GLOB pmc_sources CONFIGURE_DEPENDS pmc/*.cpp)
add_library(slam_pmc STATIC ${pmc_sources})
target_include_directories(slam_pmc PUBLIC pmc/include)
target_link_libraries(slam_pmc PUBLIC OpenMP::OpenMP_CXX)

file(GLOB robin_sources CONFIGURE_DEPENDS robin/src/*.cpp)
add_library(slam_robin STATIC ${robin_sources})
target_compile_features(slam_robin PUBLIC cxx_std_17)
target_include_directories(slam_robin SYSTEM PUBLIC robin/include xenium)
target_link_libraries(slam_robin PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX PRIVATE slam_pmc)

file(GLOB kiss_sources CONFIGURE_DEPENDS kiss_matcher/core/kiss_matcher/*.cpp)
add_library(slam_kiss_matcher STATIC ${kiss_sources})
target_compile_features(slam_kiss_matcher PUBLIC cxx_std_17)
target_include_directories(slam_kiss_matcher SYSTEM PUBLIC kiss_matcher/core)
target_link_libraries(slam_kiss_matcher PUBLIC slam_robin flann::flann_cpp TBB::tbb ${LZ4_LIBRARY})

add_library(slam_small_gicp STATIC
  small_gicp/small_gicp/registration/registration.cpp
  small_gicp/small_gicp/registration/registration_helper.cpp)
target_compile_features(slam_small_gicp PUBLIC cxx_std_17)
target_include_directories(slam_small_gicp SYSTEM PUBLIC small_gicp/include)
target_link_libraries(slam_small_gicp PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)

install(DIRECTORY kiss_matcher small_gicp robin pmc xenium
  DESTINATION share/rs_localization/licenses
  FILES_MATCHING PATTERN "LICENSE*"
  PATTERN "include" EXCLUDE PATTERN "core" EXCLUDE
  PATTERN "src" EXCLUDE PATTERN "small_gicp/registration" EXCLUDE)
