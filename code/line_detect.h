#ifndef _LINE_DETECT_H
#define _LINE_DETECT_H

#include "line_follow_task.h"
#include <stddef.h>
#include <stdint.h>
#include "zf_device_mt9v03x_double.h"

#define LINE_DETECT_ROW_STEP 5
#define LINE_WHITE_THRESHOLD 180 // 识别和图传使用相同阈值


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

/* 从底行起每隔 5 行记录一个入口点，不记录横向出口。 */
#if LINE_FOLLOW_TURN_SEARCH_ENABLE
#define LINE_HISTORY_ROWS 9
#else
#define LINE_HISTORY_ROWS 6
#endif
#define LINE_ENTRY_NEAR_PX 15  // 近圈搜索和恢复时允许的最大候选偏移
typedef struct
{
    int16_t col[LINE_HISTORY_ROWS];  // 第 i 行参考点对应图像行 H-1-i*STEP
    int16_t shift;
    uint8_t turn;
    uint16_t valid_mask;              // 位 i 为 1 时 col[i] 有效
    uint8_t lost_frames;             // 连续未通过入口验证的帧数，饱和计数
    uint8_t confirm_frames;          // 停车后连续找回原线的帧数
} line_history_t;

/** 只读已确认的历史。返回本帧候选，控制成功后由调用者提交新历史。 */
size_t line_detect_tracked(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],
    line_point_t *out, size_t capacity, const line_history_t *history, line_history_t *sample);

extern line_point_t points[MT9V03X_1_H / LINE_DETECT_ROW_STEP]; // 记录每行的白线中心点
extern junction_result_t junction_result;
/** 上一次入口搜索拒绝的超宽亮段数。 */
uint16_t line_detect_wide_rejects(void);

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
