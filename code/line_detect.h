#ifndef _LINE_DETECT_H
#define _LINE_DETECT_H

#include <stddef.h>
#include <stdint.h>
#include "zf_device_mt9v03x_double.h"

#define LINE_WHITE_THRESHOLD 180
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
    line_point_t center;     /**< 有效路口的中心像素点。 */
} junction_result_t;

extern line_point_t points[MT9V03X_1_H / LINE_DETECT_ROW_STEP]; // 记录每行的白线中心点
extern junction_result_t junction_result;
/** 上一次入口搜索拒绝的超宽亮段数。 */
uint16_t line_detect_wide_rejects(void);
/** 设置当前已锁定的路口出口掩码（0 表示未锁定）。 */
void line_detect_set_locked_exit(uint8_t exit_mask);

/**
 * @brief 从近端开始跟踪相连的白线，急弯时切换至逐列搜索。
 * @details 按路径顺序采样。遇断线或多个出口时结束普通路径。
 *          首次选线以图像中心列为参考。
 * @param[in] image 摄像头灰度图像。
 * @param[out] points 中心点缓冲区，按从近到远的顺序写入。
 * @param[in] capacity points 缓冲区可容纳的点数。
 * @return 实际写入的点数，未检出时返回 0。
 */
size_t line_detect(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],line_point_t *points,size_t capacity);

/**
 * @brief 带近端参考列的循迹。hint 为上一帧近端列，负数禁用参考。
 */
size_t line_detect_local(uint8_t image[MT9V03X_1_H][MT9V03X_1_W], line_point_t *out,
    size_t capacity, int hint, int radius);
/** ?????????????????????????? */
size_t line_detect_horizontal(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],
    line_point_t *out, size_t capacity, int hint, int direction);
size_t line_detect_with_hint(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],
    line_point_t *out, size_t capacity, int hint);

/**
 * @brief 发布同帧追踪时已验证的分叉出口，单出口由普通路径处理。
 * @details 将检测到的出口及其像素坐标记录到 junction_result。
 * @pre 先用同一帧图像调用 line_detect()。
 * @param[in] image 摄像头灰度图像。
 * @retval 1 有多个连续出口。
 * @retval 0 没有确认分叉。
 */
uint8_t junction_detect(uint8_t image[MT9V03X_1_H][MT9V03X_1_W]);

/**
 * @brief 从出口外侧逐像素跟踪相连的白线，按扫描间距输出中心点，不重复出口。
 * @param[in] direction 左转为 -1，直行为 0，右转为 1。
 * @return 写入 out 的点数，允许出口附近的交叉白带，离开后遇断线、过宽或边界即结束。
 */
size_t line_trace_exit(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],
    line_point_t start, int direction, line_point_t *out, size_t capacity);

#endif /* _LINE_DETECT_H */
