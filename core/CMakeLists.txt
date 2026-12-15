add_library(mcstack_core
  src/saturate.cpp
  src/pid.cpp
  src/mass_damper_axis.cpp
)
add_library(mcstack::core ALIAS mcstack_core)

# PUBLIC: anyone who links mcstack::core also gets this include path
target_include_directories(mcstack_core PUBLIC include)

mcstack_set_warnings(mcstack_core)
