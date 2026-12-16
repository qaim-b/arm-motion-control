# Warning flags and sanitizer configuration shared by every target in this repo.

# amc_target_warnings(<target>): strict warnings (as errors unless AMC_WARNINGS_AS_ERRORS=OFF).
# Third-party headers (Eigen, MuJoCo, GTest, benchmark) come in as SYSTEM includes through their
# imported targets, so these flags only apply to our own code.
function(amc_target_warnings target)
  target_compile_options(${target} PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow
    -Wnon-virtual-dtor -Wold-style-cast -Wcast-align -Woverloaded-virtual -Wnull-dereference
    -Wdouble-promotion -Wformat=2 -Wimplicit-fallthrough)
  if(AMC_WARNINGS_AS_ERRORS)
    target_compile_options(${target} PRIVATE -Werror)
  endif()
endfunction()

# Debug builds get libstdc++ bounds checks.
add_compile_definitions($<$<CONFIG:Debug>:_GLIBCXX_ASSERTIONS>)

if(AMC_SANITIZER STREQUAL "address_undefined")
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all
    -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
elseif(AMC_SANITIZER STREQUAL "thread")
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  add_link_options(-fsanitize=thread)
elseif(NOT AMC_SANITIZER STREQUAL "")
  message(FATAL_ERROR "Unknown AMC_SANITIZER='${AMC_SANITIZER}'")
endif()
