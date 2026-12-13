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
# Pull in the SDK reset_reason object even when panic.c's weak stubs
# satisfied the earlier references. Both exported modes use this link.
target_link_options(
    ${COMPONENT_LIB}
    INTERFACE "LINKER:--undefined=esp_reset_reason"
)
if(FISHBOT_ROS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FISHBOT_ROS=1)
endif()
