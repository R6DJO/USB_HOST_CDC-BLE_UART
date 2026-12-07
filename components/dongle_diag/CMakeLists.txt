idf_component_register(SRCS "src/diag.c" "src/diag_worker.c" "src/diag_console.c" "src/diag_led.c"
                    INCLUDE_DIRS "include"
                    REQUIRES log esp_timer freertos esp_ringbuf esp_system heap app_update console
                    PRIV_REQUIRES esp_app_format)
