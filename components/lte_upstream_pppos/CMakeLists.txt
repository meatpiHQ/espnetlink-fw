idf_component_register(
    SRCS "lte_upstream_pppos_status.c" "lte_upstream_pppos.c"
         "lte_upstream_pppos_cli.c"
         "lte_upstream_pppos_cli_json.c"
         "lte_upstream_pppos_monitor.c"
         "lte_upstream_pppos_at.c"
         "lte_upstream_pppos_events.c"
         "lte_upstream_pppos_usb.cpp"
         "lte_upstream_pppos_settings.c"
         "lte_upstream_pppos_http.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_netif esp_event freertos modem_manager esp_modem usb_dev_ethernet console
             espressif__usb_host_cdc_acm espressif__cjson settings_manager cmdline_manager
    # esp_ringbuf: IDF v6 no longer pulls freertos/ringbuf.h in via freertos.
    PRIV_REQUIRES esp_driver_gpio hw_config usb http_server_manager esp_http_server
                  dev_status_manager esp_ringbuf
)

# C++17 required by lte_upstream_pppos_usb.cpp (and by esp_modem headers)
set_target_properties(${COMPONENT_LIB} PROPERTIES
    CXX_STANDARD          17
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS        ON
)

# Expose esp_modem's private_include directory so lte_upstream_pppos_usb.cpp
# can include esp_private/c_api_wrapper.hpp (which is the intended interface for
# esp_modem DTE-extension developers, per the comment in c_api_wrapper.hpp).
idf_component_get_property(esp_modem_dir espressif__esp_modem COMPONENT_DIR)
if(esp_modem_dir)
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${esp_modem_dir}/private_include"
    )
endif()

