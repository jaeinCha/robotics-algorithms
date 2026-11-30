add_executable(astar_test test_astar.cpp)
target_include_directories(astar_test PRIVATE ${PROJECT_SOURCE_DIR}/common/cpp)
target_compile_definitions(astar_test PRIVATE CASES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../cases")
add_test(NAME astar COMMAND astar_test)

add_executable(astar_example example.cpp)
target_include_directories(astar_example PRIVATE ${PROJECT_SOURCE_DIR}/common/cpp)
