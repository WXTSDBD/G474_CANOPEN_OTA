/**
 * @file app_uart_dispatch_service.h
 * @brief Mutual-exclusion UART dispatcher: CLI line trigger OR OTA paged session.
 */
#ifndef APP_UART_DISPATCH_SERVICE_H
#define APP_UART_DISPATCH_SERVICE_H

void app_uart_dispatch_service_init(void);
void app_uart_dispatch_service_poll(void);

#endif /* APP_UART_DISPATCH_SERVICE_H */

