include("${CMAKE_CURRENT_LIST_DIR}/app_sources.cmake")
idf_component_register(
    SRCS ${FISHBOT_APP_SOURCES} "xp_devices.c" "network.c" "session.c"
    PRIV_INCLUDE_DIRS "." ${FISHBOT_APP_INCLUDES}
    PRIV_REQUIRES xp_fishbot_board micro_ros_espidf_component esp_timer
                  esp_wifi nvs_flash esp_event esp_netif esp_system
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE FISHBOT_ROS=1)
