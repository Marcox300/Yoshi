# Este componente solo "pega" ESP-IDF con src/ e include/.
# vl53l0x.c (C) se compila desde ../src; las clases C++ desde ../src/yoshi.
# Drivers por componente (esp_driver_*): existen desde IDF 5.3 y en IDF 6 "driver" ya no los reexporta.
idf_component_register(
    SRC_DIRS      "../src" "../src/yoshi"
    INCLUDE_DIRS  "../include"
    REQUIRES      esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_driver_i2c esp_timer
)
# rcutils/error_handling.h pide __STDC_WANT_LIB_EXT1__=1 cuando <stdlib.h> ya esta incluido; con picolibc
# (IDF 6) deja errno_t sin declarar. A 0 desde el principio no cambia nada en IDF 5.x (newlib).
target_compile_definitions(${COMPONENT_LIB} PRIVATE __STDC_WANT_LIB_EXT1__=0)
