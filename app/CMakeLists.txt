add_executable(mcstack_app main.cpp)
target_link_libraries(mcstack_app PRIVATE mcstack::core)
mcstack_set_warnings(mcstack_app)