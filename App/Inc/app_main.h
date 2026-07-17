#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "app_common.h"

void app_main_init(void);
void app_main_run(void);
void app_main_10ms_tick(void);
bool app_main_is_healthy(void);
uint32_t app_main_get_uptime_ms(void);
uint32_t app_main_get_uptime_s(void);
void app_main_feed_watchdog(void);

#endif
