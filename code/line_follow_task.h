#ifndef LINE_FOLLOW_TASK_H_INCLUDED
#define LINE_FOLLOW_TASK_H_INCLUDED

/* 0: existing serial camera debug mode. 1: enable autonomous line following. */
#ifndef LINE_FOLLOW_ENABLE
#define LINE_FOLLOW_ENABLE 0
#endif

/* Existing CPU0 CCU60_CH0 control period. */
#define LINE_FOLLOW_CONTROL_MS 10U

/* CPU0: initialize chassis, IPM and camera 1 before starting the PIT. */
void line_follow_task_init(void);

/* CPU0 foreground: process at most one completed frame; never send UART data. */
void line_follow_task_poll(void);

/* CPU0 CCU60_CH0 interrupt: consume the latest command and drive the chassis. */
void line_follow_task_control_tick(void);

#endif