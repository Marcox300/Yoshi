set(PRUEBA_SENSOR "principal" CACHE STRING "principal, tof_izq, tof_der, gy85 o bus_i2c")
set(APP_SOURCE "${CMAKE_CURRENT_LIST_DIR}/main.c")
set(APP_SRCS "${APP_SOURCE}" "${CMAKE_CURRENT_LIST_DIR}/vl53l0x.c")

if(PRUEBA_SENSOR STREQUAL "tof_izq")
    set(APP_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../tests/tof_single_main.c")
    set(APP_SRCS "${APP_SOURCE}" "${CMAKE_CURRENT_LIST_DIR}/vl53l0x.c")
elseif(PRUEBA_SENSOR STREQUAL "tof_der")
    set(APP_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../tests/tof_single_main.c")
    set(APP_SRCS "${APP_SOURCE}" "${CMAKE_CURRENT_LIST_DIR}/vl53l0x.c")
elseif(PRUEBA_SENSOR STREQUAL "gy85")
    set(APP_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../tests/imu_main.c")
    set(APP_SRCS "${APP_SOURCE}")
elseif(PRUEBA_SENSOR STREQUAL "bus_i2c")
    set(APP_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../tests/i2c_bus_main.c")
    set(APP_SRCS "${APP_SOURCE}" "${CMAKE_CURRENT_LIST_DIR}/vl53l0x.c")
elseif(NOT PRUEBA_SENSOR STREQUAL "principal")
    message(FATAL_ERROR "PRUEBA_SENSOR debe ser principal, tof_izq, tof_der, gy85 o bus_i2c")
endif()

idf_component_register(
    SRCS ${APP_SRCS}
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer
)

if(PRUEBA_SENSOR STREQUAL "tof_izq")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        TOF_TEST_XSHUT_GPIO=16 TOF_TEST_OTHER_XSHUT_GPIO=17 TOF_TEST_NAME=\"ToF_izquierdo\")
elseif(PRUEBA_SENSOR STREQUAL "tof_der")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        TOF_TEST_XSHUT_GPIO=17 TOF_TEST_OTHER_XSHUT_GPIO=16 TOF_TEST_NAME=\"ToF_derecho\")
endif()

message(STATUS "Aplicacion seleccionada para ESP32: ${PRUEBA_SENSOR}")
