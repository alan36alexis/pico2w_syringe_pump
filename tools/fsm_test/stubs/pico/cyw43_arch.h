#pragma once
/* La simulación no tiene red. */
#define cyw43_arch_lwip_begin() ((void)0)
#define cyw43_arch_lwip_end() ((void)0)
#define cyw43_wifi_leave(state, itf) ((void)0)
#define cyw43_arch_disable_sta_mode() ((void)0)
#define cyw43_arch_enable_sta_mode() ((void)0)
