# Este componente solo "pega" ESP-IDF con src/ e include/.
# vl53l0x.c (C) se compila desde ../src; las clases C++ desde ../src/yoshi.
idf_component_register(
    SRC_DIRS      "../src" "../src/yoshi"
    INCLUDE_DIRS  "../include"
    REQUIRES      driver esp_timer
)
