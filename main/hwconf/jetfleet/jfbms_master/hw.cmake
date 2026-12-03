# The master owns the SAR ADC in continuous mode (jfbms_master_fast_adc.c),
# which also provides adc_init/adc_get_voltage, so drop the one-shot driver.
list(REMOVE_ITEM COMPONENT_SRCS "adc.c")
list(APPEND HW_LDFRAGMENTS "${CMAKE_CURRENT_LIST_DIR}/adc_monitor.lf")
# Slaves are aggregated into one pack, beyond the default 50 cells.
list(APPEND HW_COMPILE_DEFINITIONS BMS_MAX_CELLS=255)
