idf_component_register(
    SRCS "main.cpp" "ble_setup.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp32-camera esp_new_jpeg human_face_detect human_face_recognition pedestrian_detect driver fatfs sdmmc esp_timer nvs_flash esp_wifi esp_event esp_netif esp_http_client esp-tls bt
)

idf_build_get_property(project_dir PROJECT_DIR)
set(face_model_asm "${project_dir}/.pio/build/xiao/human_face_detect.espdl.S")
target_sources(${COMPONENT_LIB} PRIVATE "${face_model_asm}")
set_source_files_properties("${face_model_asm}" PROPERTIES LANGUAGE ASM)

set(person_model_asm "${project_dir}/.pio/build/xiao/pedestrian_detect.espdl.S")
target_sources(${COMPONENT_LIB} PRIVATE "${person_model_asm}")
set_source_files_properties("${person_model_asm}" PROPERTIES LANGUAGE ASM)

set(face_feat_asm "${project_dir}/.pio/build/xiao/human_face_feat.espdl.S")
target_sources(${COMPONENT_LIB} PRIVATE "${face_feat_asm}")
set_source_files_properties("${face_feat_asm}" PROPERTIES LANGUAGE ASM)
