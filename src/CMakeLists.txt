# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

file(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)
idf_component_register(
    SRCS ${app_sources}
    REQUIRES esp_driver_rmt esp_driver_gptimer esp_driver_gpio esp_driver_uart
             esp_driver_spi esp_driver_i2c esp_hal_rmt esp_hal_ledc
             esp_hw_support esp_timer esp_partition nvs_flash soc hal
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE _WINDBURST_RX)
