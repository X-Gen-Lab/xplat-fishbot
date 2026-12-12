include("${CMAKE_CURRENT_LIST_DIR}/app_sources.cmake")
if(FISHBOT_ROS)
    list(APPEND FISHBOT_APP_SOURCES "network.c" "session.c")
    list(
        APPEND FISHBOT_APP_REQUIRES
        micro_ros_espidf_component
        esp_wifi
        nvs_flash
        esp_event
        esp_netif
    )
endif()
idf_component_register(
    SRCS ${FISHBOT_APP_SOURCES}
    PRIV_INCLUDE_DIRS "." ${FISHBOT_APP_INCLUDES}
    PRIV_REQUIRES ${FISHBOT_APP_REQUIRES}
)
if(FISHBOT_ROS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FISHBOT_ROS=1)
endif()
