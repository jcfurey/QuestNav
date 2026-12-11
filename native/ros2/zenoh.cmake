# Use a TCP or UDP unicast client. Keep all Zenoh implementation symbols private to
# libquestnav_ros2 so the Linux test plugin can coexist with the ROS RMW.
set(ZENOH_PICO_SOURCE "$ENV{ZENOH_PICO_SOURCE}" CACHE PATH "Eclipse zenoh-pico 1.10.2 source")
if(NOT EXISTS "${ZENOH_PICO_SOURCE}/version.txt")
  message(FATAL_ERROR "Set ZENOH_PICO_SOURCE to the zenoh-pico 1.10.2 checkout")
endif()
file(STRINGS "${ZENOH_PICO_SOURCE}/version.txt" pico_version LIMIT_COUNT 1)
if(NOT pico_version STREQUAL "1.10.2")
  message(FATAL_ERROR "Expected zenoh-pico 1.10.2, got ${pico_version}")
endif()

# xxHash is used header-only for the RMW publisher GID, also on Android.
find_file(XXHASH_HEADER xxhash.h REQUIRED NO_CMAKE_FIND_ROOT_PATH)
configure_file("${XXHASH_HEADER}" "${CMAKE_CURRENT_BINARY_DIR}/xxhash.h" COPYONLY)

# Apply the handshake and teardown fixes to build-local copies. Keep the
# external checkout intact and fail if the pinned source no longer matches.
function(questnav_fix_pico)
  find_program(PATCH_PROGRAM patch REQUIRED NO_CMAKE_FIND_ROOT_PATH)
  set(fixes "${CMAKE_CURRENT_SOURCE_DIR}/zenoh-pico-1.10.2.patch")
  set(staging "${CMAKE_CURRENT_BINARY_DIR}/pico_staging")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${fixes}")
  set(files protocol/codec.c session/utils.c)
  foreach(path IN LISTS files)
    configure_file("${ZENOH_PICO_SOURCE}/src/${path}" "${staging}/${path}" COPYONLY)
  endforeach()
  execute_process(COMMAND "${PATCH_PROGRAM}" -p1 --batch --fuzz=0 -i "${fixes}"
    WORKING_DIRECTORY "${staging}" COMMAND_ERROR_IS_FATAL ANY)
  foreach(path IN LISTS files)
    set(out "${CMAKE_CURRENT_BINARY_DIR}/pico_fixed/${path}")
    configure_file("${staging}/${path}" "${out}" COPYONLY)
    set_property(SOURCE "${ZENOH_PICO_SOURCE}/src/${path}" TARGET_DIRECTORY zenohpico_static
      PROPERTY HEADER_FILE_ONLY ON)
    target_sources(zenohpico_static PRIVATE "${out}")
  endforeach()
endfunction()

function(questnav_zenoh)
  set(BUILD_SHARED_LIBS OFF)
  set(BUILD_EXAMPLES OFF)
  set(BUILD_TESTING OFF)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  set(ZP_PLATFORM posix_compatible CACHE STRING "Zenoh POSIX platform")
  set(Z_FEATURE_LINK_UDP_MULTICAST 0 CACHE STRING "")
  set(Z_FEATURE_LINK_UDP_UNICAST 1 CACHE STRING "")
  set(Z_TRANSPORT_CONNECT_TIMEOUT 350 CACHE STRING "")
  set(Z_TRANSPORT_LEASE 5000 CACHE STRING "")
  # Avoid busy polling a TCP stream between EOF and lease expiry.
  set(Z_RUNTIME_IDLE_READ_TASK_SLEEP 1 CACHE STRING "")
  set(Z_FEATURE_MULTICAST_TRANSPORT 0 CACHE STRING "")
  set(Z_FEATURE_SCOUTING 0 CACHE STRING "")
  set(Z_FEATURE_UNICAST_PEER 0 CACHE STRING "")
  set(Z_FEATURE_UNSTABLE_API 1 CACHE STRING "")
  set(Z_FEATURE_ADVANCED_SUBSCRIPTION 1 CACHE STRING "")
  set(Z_FEATURE_CONNECTIVITY 1 CACHE STRING "")
  # The app reopens the session with fresh clock and segment IDs after disconnect.
  set(Z_FEATURE_AUTO_RECONNECT 0 CACHE STRING "")
  set(BATCH_UNICAST_SIZE 16384 CACHE STRING "")
  set(FRAG_MAX_SIZE 32768 CACHE STRING "")
  add_subdirectory("${ZENOH_PICO_SOURCE}" zenoh-pico EXCLUDE_FROM_ALL)
  set_target_properties(zenohpico_static PROPERTIES C_VISIBILITY_PRESET hidden)

  questnav_fix_pico()

  # Pico enables -Werror in Debug. The client-only POSIX feature set leaves
  # upstream peer variables unused and GCC diagnoses its 16-bit shifts.
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(zenohpico_static PRIVATE -Wno-error)
  endif()
  set_property(SOURCE "${ZENOH_PICO_SOURCE}/src/link/transport/tcp/tcp_posix.c"
    "${ZENOH_PICO_SOURCE}/src/system/unix/system.c" TARGET_DIRECTORY zenohpico_static
    APPEND PROPERTY COMPILE_OPTIONS -include "${CMAKE_CURRENT_SOURCE_DIR}/zenoh_posix.h")
endfunction()
questnav_zenoh()
