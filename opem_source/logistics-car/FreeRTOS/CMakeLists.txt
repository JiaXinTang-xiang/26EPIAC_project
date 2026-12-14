add_library(freertos_kernel STATIC)

target_sources(freertos_kernel PRIVATE
    source/list.c
    source/queue.c
    source/tasks.c
    source/timers.c
    source/event_groups.c
    source/stream_buffer.c
    portable/MemMang/heap_4.c
    portable/GCC/ARM_CM7/r0p1/port.c
)

target_include_directories(freertos_kernel PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/portable/GCC/ARM_CM7/r0p1
    ${CMAKE_SOURCE_DIR}/User/Config
)
