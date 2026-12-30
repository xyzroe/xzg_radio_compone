# xzg_radio_component: Zigbee / Thread radio chip tools (probes, detection, firmware model / version parsing, flashing).
# Nothing is compiled unless CONFIG_XZG_ZIGBEE_RADIO is set; the headers in include/ are always exported.
# UART and control lines come from the application through zb_radio_io_t callbacks (include/zb_radio.h).
set(srcs)
if(CONFIG_XZG_ZIGBEE_RADIO)
    # probes, detection, firmware manifests + the pure codecs they need (MT, ZBOSS frames; ASH is header-only)
    list(APPEND srcs "src/zb_radio.c" "src/zb_radio_ezsp.c" "src/zb_radio_detect.c" "src/zb_radio_fw.c" "src/mt.c" "src/zboss_frame.c" "src/zb_scan.c" "src/zb_nv.c" "src/zb_ieee.c")
    if(CONFIG_XZG_ZIGBEE_RADIO_BACKUP)
        # network backup / restore (include/zb_backup.h)
        list(APPEND srcs "src/zb_backup.c")
    endif()
    if(CONFIG_XZG_ZIGBEE_RADIO_FLASH)
        # firmware flashing (include/zb_flash.h): dispatcher + TI BSL / Gecko XMODEM / Espressif ROM engines
        list(APPEND srcs "src/zb_flash.c" "src/zb_flash_ti.c" "src/zb_flash_gecko.c" "src/zb_flash_esp.c")
    endif()
endif()
idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    PRIV_REQUIRES esp_timer)
