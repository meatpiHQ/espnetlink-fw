# Host test compiles ONLY the pure status-LED policy (main_status_led_policy.c):
# no RTOS, no I2C, no component calls. led_manager's public header supplies
# the indication types.
set(fw_main "${CMAKE_CURRENT_LIST_DIR}/../..")
set(led_dir "${CMAKE_CURRENT_LIST_DIR}/../../../components/led_manager")

idf_component_register(
    SRCS "test_main.c"
         "${fw_main}/main_status_led_policy.c"
    INCLUDE_DIRS "${fw_main}" "${led_dir}/include"
    REQUIRES unity
)
