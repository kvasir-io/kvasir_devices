# kvasir_cyw43_firmware(): the target kvasir::cyw43_firmware - the CYW43439's firmware, CLM and NVRAM images that the
# radio driver (src/kvasir/Net/drivers/Cyw43, Cyw43Firmware.hpp) downloads into the chip, as generated C++ headers
# (<kvasir_cyw43_firmware/Cyw43CombinedImage.hpp>, <kvasir_cyw43_firmware/Cyw43NvramImage.hpp>).
#
# The images are vendor data, not part of this repository: they come from the cyw43-driver (firmware/), fetched at a
# pinned tag, under that driver's licence - use and redistribution only with Raspberry Pi semiconductor devices, the
# copyright notice kept (docs/Net/NOTICE.md; a firmware image that carries them has to carry the notice in its
# documentation). tools/cyw43_blob_to_header.py turns the vendor's C headers into word arrays at configure time.
#
# Only what uses the radio calls this (a firmware's radio images, the host tests of the driver), so nothing else fetches
# the driver. Offline: -DFETCHCONTENT_SOURCE_DIR_CYW43_DRIVER=<a cyw43-driver checkout at that tag> (pico-sdk's
# lib/cyw43-driver is one).
include_guard(GLOBAL)

set(KVASIR_CYW43_DRIVER_TAG
    v1.1.1
    CACHE STRING "the cyw43-driver tag whose firmware/ the CYW43 images come from")

function(kvasir_cyw43_firmware)
    if(TARGET kvasir_cyw43_firmware)
        return()
    endif()
    set(tools "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../tools")
    include(FetchContent)
    FetchContent_Declare(
        cyw43_driver
        GIT_REPOSITORY https://github.com/georgerobotics/cyw43-driver.git
        GIT_TAG ${KVASIR_CYW43_DRIVER_TAG}
        GIT_SHALLOW TRUE
        GIT_SUBMODULES "" SOURCE_SUBDIR fetch-only)
    FetchContent_MakeAvailable(cyw43_driver)

    set(firmware "${cyw43_driver_SOURCE_DIR}/firmware/w43439A0_7_95_49_00_combined.h")
    set(nvram "${cyw43_driver_SOURCE_DIR}/firmware/wifi_nvram_43439.h")
    foreach(input "${firmware}" "${nvram}")
        if(NOT EXISTS "${input}")
            message(FATAL_ERROR "kvasir_cyw43_firmware: cyw43-driver ${KVASIR_CYW43_DRIVER_TAG} has no ${input}")
        endif()
    endforeach()
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    set(out "${CMAKE_BINARY_DIR}/kvasir_cyw43_firmware")
    execute_process(COMMAND ${Python3_EXECUTABLE} -B "${tools}/cyw43_blob_to_header.py" --firmware "${firmware}" --nvram
                            "${nvram}" --out "${out}" RESULT_VARIABLE result)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "kvasir_cyw43_firmware: tools/cyw43_blob_to_header.py failed (${result})")
    endif()
    set_property(
        DIRECTORY
        APPEND
        PROPERTY CMAKE_CONFIGURE_DEPENDS "${firmware}" "${nvram}" "${tools}/cyw43_blob_to_header.py")

    add_library(kvasir_cyw43_firmware INTERFACE)
    # SYSTEM: generated data, not held to the warning set
    target_include_directories(kvasir_cyw43_firmware SYSTEM INTERFACE "${out}")
    add_library(kvasir::cyw43_firmware ALIAS kvasir_cyw43_firmware)
endfunction()
