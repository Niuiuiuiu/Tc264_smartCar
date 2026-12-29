/**
 * @file pure_pursuit.h
 * @brief 根据 IPM 地面路径点计算差速底盘的循迹指令。
 * @details 输入采用车体坐标系，原点为车中心在地面的投影，
 *          x 向前为正，y 向左为正，单位为 m。
 */
#ifndef PURE_PURSUIT_H_INCLUDED
#define PURE_PURSUIT_H_INCLUDED

#include <stddef.h>
#include <stdint.h>
#include "ipm.h"

/** @brief 路口出口的位标志，可按位或组成出口掩码。 */
enum
{
    PURE_PURSUIT_EXIT_LEFT = 1U << 0,     /**< 左转出口。 */
    PURE_PURSUIT_EXIT_STRAIGHT = 1U << 1, /**< 直行出口。 */
    PURE_PURSUIT_EXIT_RIGHT = 1U << 2     /**< 右转出口。 */
};

/**
 * @brief 循迹参数。
 * @note 路口速度须大于 0 且不高于巡航速度，解除锁定所需帧数至少为 1。
 */
typedef struct
{
    float lookahead_m;             /**< 前视圆半径，单位 m，最小约为 0.001 m。 */
    float cruise_speed_mps;        /**< 普通路段的基准速度，单位 m/s，须为有限正值。 */
    float junction_speed_mps;      /**< 路口内跟踪已选出口的基准速度，单位 m/s。 */
    float max_omega_radps;         /**< 角速度绝对值上限，单位 rad/s，须为有限正值。 */
    uint8_t junction_clear_frames; /**< 解除出口锁定所需的连续无路口且可循迹的帧数。 */
} pure_pursuit_config_t;

typedef enum {
    PP_FAILURE_NONE, PP_FAILURE_INVALID, PP_FAILURE_EXIT, PP_FAILURE_TARGET
} pure_pursuit_failure_t;

/** @brief 跨帧保存的路口状态，首次调用前清零。 */
typedef struct
{
    uint8_t locked_exit;   /**< 已锁定出口的单个位标志，0 表示未锁定。 */
    uint8_t clear_frames; /**< 锁定期间连续收到的无路口且可循迹的帧数。 */
    int8_t turn_hint;       /**< Recent turn direction: +1 left, -1 right, 0 disabled. */
    pure_pursuit_failure_t failure;  // 最近一次计算的失败原因
} pure_pursuit_state_t;

/** @brief 当前帧的路口检测结果及出口地面坐标。 */
typedef struct
{
    uint8_t detected;            /**< 非 0 表示已确认需要选路的岔口。 */
    uint8_t exit_mask;           /**< 只置位 IPM 转换成功的出口。 */
    ipm_ground_point_t left;     /**< 左转出口地面点，由 PURE_PURSUIT_EXIT_LEFT 位指示有效。 */
    ipm_ground_point_t straight; /**< 直行出口地面点，由 PURE_PURSUIT_EXIT_STRAIGHT 位指示有效。 */
    ipm_ground_point_t right;    /**< 右转出口地面点，由 PURE_PURSUIT_EXIT_RIGHT 位指示有效。 */
    uint8_t path_exit;           /**< 路径已包含的出口位，0 表示路径仅到路口中心。 */
} pure_pursuit_junction_t;

/** @brief 沿用锁定方向，未锁定时按直、左、右选路。不可用返回 0，不修改状态。 */
uint8_t pure_pursuit_select_exit(const pure_pursuit_state_t *state,
    const pure_pursuit_junction_t *junction);

/** @brief 发给底盘的目标车速和角速度。 */
typedef struct
{
    float target_vel;   /**< 目标线速度，单位 m/s，向前为正。 */
    float target_omega; /**< 目标角速度，单位 rad/s，左转为正。 */
    float aim_x, aim_y; // Ground target for TC01 overlay only.
} pure_pursuit_command_t;

/** @brief 当前帧的循迹结果。 */
typedef enum
{
    PURE_PURSUIT_STOP = 0, /**< 输出停车指令。 */
    PURE_PURSUIT_TRACK,   /**< 跟踪普通路段。 */
    PURE_PURSUIT_JUNCTION /**< 跟踪当前路口锁定的出口。 */
} pure_pursuit_status_t;

/**
 * @brief 根据一帧新图像对应的路径点更新循迹指令。
 * @details 沿路径由近到远查找前视目标。相邻有效点跨越前视圆时取线段与圆的交点。
 *          遇到圆上或圆外的有效点且无法插值时，直接取该点。遇无效点截断，圆内取最远有效点，
 *          并按目标距离与前视半径的比值降低车速。
 *          短前视减速后，连续至少4个有效地面点时启用最低规划速度。
 *          目标点 (x, y) 对应的曲率为 @c 2*y/(x*x+y*y)，
 *          再按角速度上限降低车速，最后用线速度乘曲率得到角速度。
 *          检测到路口时按直行、左转、右转的优先级锁定一个可用出口，
 *          路径中尚未包含出口时补上出口点。路口内丢失已锁定的出口则停车。
 *          路口消失后继续沿有效路径循迹，连续确认后解除锁定。
 *
 * @param[in,out] state 跨帧状态，首次调用前清零，后续帧沿用同一个对象。
 * @param[in] config 循迹参数，不能为 NULL。
 * @param[in] path 由近到远排列的 IPM 地面点。可延伸至所选出口之后，此时须设置 path_exit。
 *                 count 为 0 时可传 NULL。
 * @param[in] count path 中的点数。
 * @param[in] junction 当前帧的路口数据。传 NULL 或 detected 为 0 表示未检测到路口。
 * @param[out] command 底盘目标指令。返回 PURE_PURSUIT_STOP 时，非 NULL 的输出会被清零。
 *
 * @retval PURE_PURSUIT_STOP 参数无效、找不到可用目标、锁定的出口不可用或与路径不符。
 * @retval PURE_PURSUIT_TRACK 已生成普通路段的循迹指令。
 * @retval PURE_PURSUIT_JUNCTION 已生成跟踪所选路口出口的指令。
 */
pure_pursuit_status_t pure_pursuit_update(pure_pursuit_state_t *state,
    const pure_pursuit_config_t *config, const ipm_ground_point_t *path,
    size_t count, const pure_pursuit_junction_t *junction,
    pure_pursuit_command_t *command);

#endif