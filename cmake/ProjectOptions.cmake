option(MCSTACK_WARNINGS_AS_ERRORS "Treat compiler warnings as error" OFF)
option(MCSTACK_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

function(mcstack_set_warnings target)
    target_compile_options(${target} PRIVATE
        -Wall -Wextra -Wpedantic
        -Wshadow             # a local variable hides another one
        -Wconversion         # implicit conversions that can lose data (double -> int)
        -Wsign-conversion    # signed <-> unsigned mix-ups
        -Wold-style-cast     # C-style casts instead of static_cast
        -Wnon-virtual-dtor   # base class with virtual functions but no virtual destructor
    )
    if(MCSTACK_WARNINGS_AS_ERRORS)
        target_compile_options(${target} PRIVATE -Werror)
    endif()
endfunction()

if(MCSTACK_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
