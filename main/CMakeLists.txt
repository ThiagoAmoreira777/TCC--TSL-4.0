idf_component_register(SRCS "main.c" "motion.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES driver esp_adc hal soc esp_timer)
