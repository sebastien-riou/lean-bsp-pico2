# lean-bsp-pico2: one pico-sdk firmware made of this BSP's board support and one lean-bsp application.
#
# bsp_cli.py configures it (`lbsp build`); not meant to be configured by hand. It passes
#   LEAN_BSP_APP_CMAKE   the file it wrote with the application: LEAN_BSP_APP_NAME, _SOURCES,
#                        _INCLUDE_DIRS, _DEFINES, _LINKER_SCRIPT, and _LIB and _LINK_FLAGS for an
#                        archive the application built itself ([app.build])
#   LEAN_BSP_OUTPUT_DIR  where the firmware goes: the lean-bsp build directory
# and the pico-sdk settings: PICO_SDK_PATH, PICO_PLATFORM (the core), PICO_TOOLCHAIN_PATH,
# PICO_GCC_TRIPLE, and PICO_NO_PICOTOOL, since lean-hwbridge loads the ELF itself (no UF2 needed).
cmake_minimum_required(VERSION 3.13...3.31)

if(NOT LEAN_BSP_APP_CMAKE)
    message(FATAL_ERROR "LEAN_BSP_APP_CMAKE is not set: lean-bsp's `build` configures this project")
endif()
include(${LEAN_BSP_APP_CMAKE})

# The heap use is counted by src/bsp_heap.c, lean-bsp's, which wraps malloc and its kin itself: pico-sdk's
# own wrappers (pico_malloc) are left out.
set(SKIP_PICO_MALLOC 1)

set(PICO_BOARD pico2 CACHE STRING "Board type")
include(pico_sdk_import.cmake)
project(lean_bsp_pico2 C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

# The application, with only its own include directories and defines, and the contract header
add_executable(firmware src/bsp_pico2.c src/bsp_nvm.c src/bsp_heap.c)
if(LEAN_BSP_APP_SOURCES)
    add_library(lean_app OBJECT ${LEAN_BSP_APP_SOURCES})
    target_include_directories(lean_app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include ${LEAN_BSP_APP_INCLUDE_DIRS})
    target_compile_definitions(lean_app PRIVATE ${LEAN_BSP_APP_DEFINES})
    # Each function and object in its own section, as pico-sdk compiles everything else, so that
    # --gc-sections drops what the application never calls (code for helpers in a one-core build)
    if(NOT PICO_NO_GC_SECTIONS)
        target_compile_options(lean_app PRIVATE -ffunction-sections -fdata-sections)
    endif()
    # The application's own flags (app.toml cflags, contract 1.7): after the build type's and the ones
    # above, so that they win
    target_compile_options(lean_app PRIVATE ${LEAN_BSP_APP_CFLAGS})
    target_sources(firmware PRIVATE $<TARGET_OBJECTS:lean_app>)
endif()
set_target_properties(firmware PROPERTIES OUTPUT_NAME ${LEAN_BSP_APP_NAME} RUNTIME_OUTPUT_DIRECTORY ${LEAN_BSP_OUTPUT_DIR})
target_include_directories(firmware PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
# The application's BSP_ defines tune this BSP (BSP_FAULT_USB_TIMEOUT_MS, README): they reach its sources too
set(LEAN_BSP_BSP_DEFINES ${LEAN_BSP_APP_DEFINES})
list(FILTER LEAN_BSP_BSP_DEFINES INCLUDE REGEX "^BSP_")
target_compile_definitions(firmware PRIVATE ${LEAN_BSP_BSP_DEFINES})
target_link_libraries(firmware PRIVATE pico_stdlib pico_multicore hardware_watchdog hardware_xip_cache
                      hardware_flash)
# Core 1 is the application's helper and always runs on the stack the application gives it
# (bsp_helper_start): pico-sdk reserves none for it, so that the memory layout stays as it was.
target_compile_definitions(firmware PRIVATE PICO_CORE1_STACK_SIZE=0)
target_link_options(firmware PRIVATE "LINKER:--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=free")
# An archive the application built itself, linked after the objects, with the flags it needs
if(LEAN_BSP_APP_LIB)
    target_link_options(firmware PRIVATE ${LEAN_BSP_APP_LINK_FLAGS})
    target_link_libraries(firmware PRIVATE ${LEAN_BSP_APP_LIB})
endif()
pico_set_program_name(firmware ${LEAN_BSP_APP_NAME})
pico_enable_stdio_usb(firmware 1)
pico_enable_stdio_uart(firmware 0)
# linker/default.ld: pico-sdk's memmap_default.ld plus NVM region 0. An application's own script ends
# with `INCLUDE default.ld`, found through the search path below, as is pico-sdk's script.
if(LEAN_BSP_APP_LINKER_SCRIPT)
    pico_set_linker_script(firmware ${LEAN_BSP_APP_LINKER_SCRIPT})
else()
    pico_set_linker_script(firmware ${CMAKE_CURRENT_LIST_DIR}/linker/default.ld)
endif()
target_link_options(firmware PRIVATE -L${CMAKE_CURRENT_LIST_DIR}/linker
                    -L${PICO_SDK_PATH}/src/rp2_common/pico_crt0/${PICO_CHIP})
pico_add_extra_outputs(firmware)
