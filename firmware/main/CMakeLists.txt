

idf_component_register(SRCS "vscp-ws2.c" "main.c"
                            "mqtt.c" 
                            "websrv.c"
                            "websocksrv.c"
                            "keep-alive.c"
                            "urldecode.c"
                            "tcpsrv.c" 
                            "tcpsrv_tls.c"
                            "openbox.c"
                            "multicastsrv.c"
                            "udpsrv.c"
                            "nodeframe.c"
                            "callbacks-link.c"
                            "node.c"
                            "vscp-ws1.c"
                            "callbacks-ws1.c"
                            "callbacks-ws2.c"
                            "vscp-binary.c"
                            "callbacks-binary.c"
                            "powerdata.c"
                            "energyhist.c"
                            "p1parser.c"
                            "han.c"
                            "powersense.c"
                            "linkclient.c"
                            "txfilter.c"
                            "txfilter_store.c"
                            "${VSCP_FIRMWARE_DIR}/src/vscp-link-protocol.c"
                            "${VSCP_FIRMWARE_DIR}/src/vscp-firmware-helper.c"
                            "${VSCP_FIRMWARE_DIR}/src/vscp-firmware-level2.c"
                            "${VSCP_FIRMWARE_DIR}/src/vscp-crc.c"
                            "${VSCP_FIRMWARE_DIR}/src/vscp-aes.c"

                    EMBED_TXTFILES "web/power-body.html"
                                   "web/p1-default.json"
                                   "web/p1-body.html"
                                   "web/psense-body.html"
                                   "web/txfilter-body.html"
                    INCLUDE_DIRS "." 
                                  "${VSCP_FIRMWARE_DIR}/src/"
                    REQUIRES mbedtls
                             esp_adc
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
