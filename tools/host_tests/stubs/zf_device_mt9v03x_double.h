#ifndef HOST_TEST_MT9V03X_H
#define HOST_TEST_MT9V03X_H

#include <stdint.h>

#define MT9V03X_1_H 120
#define MT9V03X_1_W 188

enum { mt9v03x_1 };
extern volatile uint8_t mt9v03x_finish_flag_1;
extern volatile uint32_t mt9v03x_frame_tick_1;
extern uint8_t mt9v03x_image_1[MT9V03X_1_H][MT9V03X_1_W];
void mt9v03x_enable_frame_hold_1(void);
uint8_t mt9v03x_double_init(int mode);

#endif