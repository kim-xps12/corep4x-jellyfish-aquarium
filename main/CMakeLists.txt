if(FAST_DRAW_DEMO)
    set(app_sources main.c)
else()
    set(app_sources aquarium.c reef.c)
endif()
idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "."
    PRIV_REQUIRES corep4x_board esp_driver_ppa esp_timer esp_mm heap freertos log
)

if(NOT FAST_DRAW_DEMO)
    set_source_files_properties(reef.c PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")
endif()
