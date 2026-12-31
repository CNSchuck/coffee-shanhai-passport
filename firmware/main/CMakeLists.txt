idf_component_register(
    SRCS "main.c"
         "ble_scale.c"
         "brew_logic.c"
         "recipe.c"
         "make_logic.c"
         "cera_control.c"
         "cera_protocol.c"
         "font_cn14.c"
         "font_cn16.c"
         "probe_data.c"
         "timemore_protocol.c"
    INCLUDE_DIRS "."
    REQUIRES bsp bt esp_timer nvs_flash
)
