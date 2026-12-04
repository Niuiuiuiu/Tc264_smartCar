#include "line_detect.h"
#include "zf_device_mt9v03x_double.h"

#define LINE_DETECT_MIN_WIDTH_PX  1U
#define LINE_DETECT_MAX_WIDTH_PX  UINT16_MAX   //这里记得在实际调试的时候改
#define GRAYSCALE_THRESHOLD 150
#define JUNCTION_BOX_HALF_WIDTH_PX   20  // 左右各延伸 20 像素  对应col
#define JUNCTION_BOX_HALF_HEIGHT_PX  10  // 上下各延伸 10 像素  对应row

line_point_t points[MT9V03X_1_H / LINE_DETECT_ROW_STEP]; // 记录每行的白线中心点
junction_result_t junction_result; //记录路口信息

#include <stdlib.h>  // abs

typedef struct
{
    uint8_t valid;  // 0 表示还没找到候选点，1 表示已记录
    uint16_t row;   // 候选点所在的图像行
    uint16_t col;   // 候选点所在的图像列
} junction_candidate_t;
static junction_candidate_t candidate = {0};

size_t line_detect(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],line_point_t *points,size_t capacity)
{   
    candidate.valid = 0;  // 重置候选点状态

    size_t count = 0;
    int reference_col = MT9V03X_1_W / 2;  //记录上一次的最白线的最佳列
    int previous_width = 0;

    for (int row = MT9V03X_1_H - 1;row >= 0 && count < capacity;row -= LINE_DETECT_ROW_STEP)
    {
        const uint8_t *pixels = image[row];
        int best_col = -1;
        int best_width = 0;
        int best_distance = MT9V03X_1_W;
        int col = 0;

        while (col < MT9V03X_1_W)
        {
            if (pixels[col] <= GRAYSCALE_THRESHOLD)
            {
                ++col;
                continue;
            }

            int start = col;
            while (col < MT9V03X_1_W && pixels[col] > GRAYSCALE_THRESHOLD)
            {
                ++col;
            }

            
            // col 已经在亮段后面，所以亮段范围是 start 到 col - 1
            int width = col - start;
            if (!candidate.valid && previous_width > 0 &&start <= reference_col && reference_col < col &&
                width >= 2 * previous_width)
            {
                candidate.row = (uint16_t)row;
                candidate.col = (uint16_t)reference_col;
                candidate.valid = 1;
            }
            
            if (width < (int)LINE_DETECT_MIN_WIDTH_PX || width > (int)LINE_DETECT_MAX_WIDTH_PX)
            {
                continue;
            }

            int center = start + (width - 1) / 2;
            int distance = abs(center - reference_col);  // 计算当前亮段中心与上一次参考列的距离
            if (distance < best_distance)
            {
                best_col = center;
                best_distance = distance;
                best_width = width;
            }
        }

        if (best_col >= 0)
        {
            points[count].col = (uint16_t)best_col;
            points[count].row = (uint16_t)row;
            ++count;
            reference_col = best_col;
            previous_width = best_width; 
        }
    }

    return count;
}

uint8_t junction_detect(uint8_t image[MT9V03X_1_H][MT9V03X_1_W]){

    junction_result = (junction_result_t){0};
   
    line_point_t best_left_point = {.col = 188, .row = 120};  //不可能出现的点
    line_point_t best_right_point = {.col = 188, .row = 120};
    line_point_t best_straight_point = {.col = 188, .row = 120};

    int top_row = (int)candidate.row - JUNCTION_BOX_HALF_HEIGHT_PX;
    int bottom_row = (int)candidate.row + JUNCTION_BOX_HALF_HEIGHT_PX;
    int left_col = (int)candidate.col - JUNCTION_BOX_HALF_WIDTH_PX;
    int right_col = (int)candidate.col + JUNCTION_BOX_HALF_WIDTH_PX;

    if (top_row < 0 || bottom_row >= MT9V03X_1_H ||
    left_col < 0 || right_col >= MT9V03X_1_W){return 0;}

    if (!candidate.valid){return 0;}

    int start_row = 0;
    int midpoint_row = candidate.row;
    int best_row_left_distance = JUNCTION_BOX_HALF_WIDTH_PX;
    int i = candidate.row - JUNCTION_BOX_HALF_HEIGHT_PX;
    int j = candidate.col - JUNCTION_BOX_HALF_WIDTH_PX;
    while(i <= candidate.row + JUNCTION_BOX_HALF_HEIGHT_PX){
        if(image[i][j] <= GRAYSCALE_THRESHOLD){i++;continue;}
        start_row = i;
        while(i<=candidate.row + JUNCTION_BOX_HALF_HEIGHT_PX && image[i][j] > GRAYSCALE_THRESHOLD){i++;}
        midpoint_row = (start_row + i - 1) / 2;
        if(abs(midpoint_row - candidate.row) < best_row_left_distance){
            best_row_left_distance = abs(midpoint_row - candidate.row);
            best_left_point.col = (uint16_t)(candidate.col - JUNCTION_BOX_HALF_WIDTH_PX);
            best_left_point.row = (uint16_t)(midpoint_row);
        }
    }
    
    start_row = 0;
    midpoint_row = candidate.row;
    int best_row_right_distance = JUNCTION_BOX_HALF_WIDTH_PX;
    i = candidate.row - JUNCTION_BOX_HALF_HEIGHT_PX;
    j = candidate.col + JUNCTION_BOX_HALF_WIDTH_PX;
    while(i <= candidate.row + JUNCTION_BOX_HALF_HEIGHT_PX){
        if(image[i][j] <= GRAYSCALE_THRESHOLD){i++;continue;}
        start_row = i;
        while(i<=candidate.row + JUNCTION_BOX_HALF_HEIGHT_PX && image[i][j] > GRAYSCALE_THRESHOLD){i++;}
        midpoint_row = (start_row + i - 1) / 2;
        if(abs(midpoint_row - candidate.row) < best_row_right_distance){
            best_row_right_distance = abs(midpoint_row - candidate.row);
            best_right_point.col = (uint16_t)(candidate.col + JUNCTION_BOX_HALF_WIDTH_PX);
            best_right_point.row = (uint16_t)(midpoint_row);
        }
    }

    int best_row_straight_distance = JUNCTION_BOX_HALF_WIDTH_PX;
    int start_col = 0;
    int midpoint_col = candidate.col;
    i = candidate.row - JUNCTION_BOX_HALF_HEIGHT_PX;
    j = candidate.col - JUNCTION_BOX_HALF_WIDTH_PX;
    while(j <= candidate.col + JUNCTION_BOX_HALF_WIDTH_PX){
        if(image[i][j] <= GRAYSCALE_THRESHOLD){j++;continue;}
        start_col = j;
        while(j<=candidate.col + JUNCTION_BOX_HALF_WIDTH_PX && image[i][j] > GRAYSCALE_THRESHOLD){j++;}
        midpoint_col = (start_col + j - 1) / 2;
        if(abs(midpoint_col - candidate.col) < best_row_straight_distance){
            best_row_straight_distance = abs(midpoint_col - candidate.col);
            best_straight_point.col = (uint16_t)(midpoint_col);
            best_straight_point.row = (uint16_t)(candidate.row - JUNCTION_BOX_HALF_HEIGHT_PX);
        }
    }

    if(best_left_point.row != 120 && best_left_point.col != 188){
        junction_result.valid = 1;
        junction_result.left = best_left_point;
        junction_result.exit_mask |= 0x01;
    }
    if(best_right_point.row != 120 && best_right_point.col != 188){
        junction_result.valid = 1;
        junction_result.right = best_right_point;
        junction_result.exit_mask |= 0x04;
    }
    if(best_straight_point.row != 120 && best_straight_point.col != 188){
        junction_result.valid = 1;
        junction_result.straight = best_straight_point;
        junction_result.exit_mask |= 0x02;
    }
    if (junction_result.valid)
    {
        junction_result.center.col = candidate.col;
        junction_result.center.row = candidate.row;
    }
    return junction_result.valid;
}