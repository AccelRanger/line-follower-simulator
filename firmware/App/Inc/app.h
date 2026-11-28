/**
 * @file    app.h
 * @brief   Call app_init() once after all MX_..._Init() calls in main.c,
 *          then app_loop() forever inside while(1).
 */
#ifndef APP_H
#define APP_H

void app_init(void);
void app_loop(void);

#endif /* APP_H */
