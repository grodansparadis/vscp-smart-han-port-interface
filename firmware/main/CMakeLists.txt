

idf_component_register(SRCS "vscp-ws2.c" "main.c"
                            "mqtt.c" 
                            "websrv.c"
                            "websocksrv.c"
                            "keep-alive.c"
                            "urldecode.c"
                            "tcpsrv.c" 
                            "multicastsrv.c"
                            "udpsrv.c"
                            "callbacks-link.c"
                            "callbacks-vscp-protocol.c"
                            "vscp-ws1.c"
                            "callbacks-ws1.c"
                            "callbacks-ws2.c"
                            "vscp-binary.c"
                            "callbacks-binary.c"
                            "powerdata.c"
                            "energyhist.c"
                            "p1parser.c"
                            "han.c"
                            "linkclient.c"
                            "${VSCP_FIRMWARE_DIR}/common/vscp-link-protocol.c"
                            "${VSCP_FIRMWARE_DIR}/common/vscp-firmware-helper.c"
                            "${VSCP_FIRMWARE_DIR}/common/vscp-crc.c"
                            "${VSCP_FIRMWARE_DIR}/common/vscp-aes.c"

                    EMBED_TXTFILES "web/power-body.html"
                                   "web/p1-default.json"
                                   "web/p1-body.html"
                    INCLUDE_DIRS "." 
                                  "${VSCP_FIRMWARE_DIR}/common/"
                    REQUIRES mbedtls
                             spi_flash
                             esp_partition
                             app_update
                             nvs_flash
                             esp_http_server
                             esp_wifi
                             esp_event
                             esp_netif
                             esp_timer
                             esp-tls
                             vfs
                             spiffs
                             mqtt
                             esp_driver_uart
)
