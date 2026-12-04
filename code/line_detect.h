#ifndef _LINE_DETECT_H
#define _LINE_DETECT_H

#include <stddef.h>
#include <stdint.h>
#include "zf_device_mt9v03x_double.h"

#define LINE_DETECT_ROW_STEP 5


typedef struct
{
    uint16_t col;  // 白线中心的列
    uint16_t row;  // 所在的行
} line_point_t;

typedef struct
{
    uint8_t valid;
    uint8_t exit_mask;       // bit 0：左，bit 1：直，bit 2：右
    line_point_t left;
    line_point_t straight;
    line_point_t right;
    line_point_t center;    /* Candidate center, valid when valid != 0. */
} junction_result_t;

extern line_point_t points[MT9V03X_1_H / LINE_DETECT_ROW_STEP]; // 记录每行的白线中心点
extern junction_result_t junction_result; //记录路口信息

/**
 * @brief 从图像底部向上按固定行距横扫，提取白线中心点。
 * @details 每个扫描行最多输出一个中点，选择最靠近上一有效中点的白段。
 *          首次选线以图像中心列为参考。
 * @param[in] image 摄像头灰度图像。
 * @param[in] gray_threshold 灰度阈值，像素值大于此值时视为白色。
 * @param[out] points 中心点缓冲区，按从近到远的顺序写入。
 * @param[in] capacity points 缓冲区可容纳的点数。
 * @return 实际写入的点数，未检出时返回 0。
 */
size_t line_detect(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],line_point_t *points,size_t capacity);

/**
 * @brief 围绕候选点扫描矩形框的左、上、右三边，检测出口。
 * @details 将检测到的出口及其像素坐标记录到 junction_result。
 * @pre 先用同一帧图像调用 line_detect()。
 * @param[in] image 摄像头灰度图像。
 * @retval 1 至少检测到一个出口。
 * @retval 0 无候选点、矩形框超出图像范围，或未检测到出口。
 */
uint8_t junction_detect(uint8_t image[MT9V03X_1_H][MT9V03X_1_W]);






#endif /* _LINE_DETECT_H */