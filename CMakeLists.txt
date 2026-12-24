if(CONFIG_SHIELD_TORABO_TSUKI_LP_LEFT OR CONFIG_SHIELD_TORABO_TSUKI_LP_RIGHT)
  zephyr_library()
  zephyr_include_directories(${APPLICATION_SOURCE_DIR}/include)
  zephyr_library_sources(src/board.c src/mini_trackpad_init_reg.c)

  if(CONFIG_SHIELD_TORABO_TSUKI_LP_LEFT AND NOT CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    zephyr_library_sources(src/split_peripheral_adv_recovery.c)
  endif()

  if(CONFIG_SHIELD_TORABO_TSUKI_LP_RIGHT AND CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    zephyr_library_sources(src/central_adv_recovery.c)
  endif()
endif()
