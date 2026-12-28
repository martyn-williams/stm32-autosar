#include "TcpIp.h"
#include "TcpIp_Priv.h"
#include "lwip/tcpip.h"
#include "lwip/netif.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

static void core_ready(void *arg) {
    netif_set_default(netif_find("lo0"));
    xSemaphoreGive((SemaphoreHandle_t)arg);
}
static void start_network(void) {
    SemaphoreHandle_t ready = xSemaphoreCreateBinary();
    if (!ready) __builtin_trap();
    tcpip_init(core_ready, ready);
    xSemaphoreTake(ready, portMAX_DELAY);
    vSemaphoreDelete(ready);
}
/* The lwIP TCP/IP task services this loopback-only ECU network. */
static void poll_network(void) { taskYIELD(); }
const TcpIp_ConfigType TcpIp_Config = {start_network, poll_network};
