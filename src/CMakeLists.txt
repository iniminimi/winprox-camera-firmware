idf_component_register(
    SRCS "main.cpp" "ble_setup.cpp" "ota.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp32-camera esp_new_jpeg human_face_detect human_face_recognition pedestrian_detect driver fatfs sdmmc esp_timer nvs_flash esp_wifi esp_event esp_netif esp_http_client esp-tls bt app_update esp_partition esp_app_format mbedtls
)

# De modellen (gezichten, personen, gezichtskenmerken) staan niet meer in de firmware maar
# in eigen partities (partitions.csv, *_MODEL_IN_FLASH_PARTITION). Een update op afstand
# vervangt zo alleen de code; de modellen blijven staan. Ze gaan mee bij de eerste USB-flash.
