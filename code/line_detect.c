#include "line_detect.h"
#include "zf_device_mt9v03x_double.h"

#define LINE_DETECT_MIN_WIDTH_PX  1U
#define LINE_DETECT_MAX_WIDTH_PX  18
#define GRAYSCALE_THRESHOLD LINE_WHITE_THRESHOLD
#define JUNCTION_BOX_HALF_WIDTH_PX   15  // 左右各延伸 15 像素  对应col
#define JUNCTION_BOX_HALF_HEIGHT_PX  10  // 上下各延伸 10 像素  对应row

line_point_t points[MT9V03X_1_H / LINE_DETECT_ROW_STEP]; // 记录每行的白线中心点
junction_result_t junction_result; //记录路口信息

#include <stdlib.h>  // abs

#define LINE_SEARCH_RADIUS_PX 15
#define LINE_MAX_MISSING_ROWS 2
#define LINE_PREDICT_MAX_SHIFT_PX 12
#define EXIT_VERIFY_PX 10

typedef uint8_t (*gray_image_t)[MT9V03X_1_W];
typedef struct { int lo, hi; } span_t;
static junction_result_t candidate;
static uint16_t wide_rejects;
static uint8_t locked_exit;

void line_detect_set_locked_exit(uint8_t exit_mask)
{
    locked_exit = exit_mask;
}

uint16_t line_detect_wide_rejects(void)
{
    return wide_rejects;
}

static int midpoint(span_t s) { return (s.lo + s.hi) / 2; }
static int span_width(span_t s) { return s.hi - s.lo + 1; }
static int limit(int x, int lo, int hi) { return x < lo ? lo : (x > hi ? hi : x); }

static int trace_white(gray_image_t image, int sideways, int along, int across)
{
    return (sideways ? image[across][along] : image[along][across]) > GRAYSCALE_THRESHOLD;
}

/* 每次只前进一像素。新截面必须和上一截面八连通，预测只用于在相连亮段之间择优。 */
static int next_span(gray_image_t image, int side, int along, span_t prev,
    int prediction, span_t *result)
{
    int width = side ? MT9V03X_1_H : MT9V03X_1_W;
    int length = side ? MT9V03X_1_W : MT9V03X_1_H;
    int best = LINE_SEARCH_RADIUS_PX + 1;
    if (along < 0 || along >= length) return 0;
    int first = limit(prev.lo - 1, 0, width - 1);
    int last = limit(prev.hi + 1, 0, width - 1);
    for (int i = first; i <= last; ++i)
    {
        if (!trace_white(image, side, along, i)) continue;
        span_t s = {i, i};
        while (s.lo > 0 && trace_white(image, side, along, s.lo - 1)) --s.lo;
        while (s.hi + 1 < width && trace_white(image, side, along, s.hi + 1)) ++s.hi;
        int distance = abs(limit(prediction, s.lo, s.hi) - prediction);
        if (distance < best)
        {
            *result = s;
            best = distance;
        }
        i = s.hi;
    }
    return best <= LINE_SEARCH_RADIUS_PX;
}

/* 近端斜线的水平截面较宽。允许上下连续且不超过两倍正常宽度的近端白带，突变交给出口检测。 */
static int near_band(int row, span_t s)
{
    return row >= MT9V03X_1_H / 2 && span_width(s) <= LINE_DETECT_MAX_WIDTH_PX * 2;
}

static int continues_up(gray_image_t image, int row, span_t s)
{
    int origin = midpoint(s);
    for (int i = 1; i <= LINE_DETECT_ROW_STEP; ++i)
    {
        if (!next_span(image, 0, row - i, s, origin, &s)) return 0;
    }
    return 1;
}

static junction_result_t inspect_turn_slope(gray_image_t image, line_point_t center, int slope);
static junction_result_t inspect_turn(gray_image_t image, line_point_t center);

/* 仅第一次允许全行寻找入口。历史参考只影响近端相近候选的排序。 */
static int seed_line(gray_image_t image, span_t *seed, int hint, int radius)
{
    for (int y = MT9V03X_1_H - 1; y >= (radius >= 0 ? MT9V03X_1_H / 2 : 0); y -= LINE_DETECT_ROW_STEP)
    {
        int best = 4 * MT9V03X_1_W;
        for (int x = 0; x < MT9V03X_1_W; )
        {
            if (image[y][x] <= GRAYSCALE_THRESHOLD) { ++x; continue; }
            span_t s = {x, x};
            while (++x < MT9V03X_1_W && image[y][x] > GRAYSCALE_THRESHOLD) ++s.hi;
            if (span_width(s) < (int)LINE_DETECT_MIN_WIDTH_PX) continue;
            if (span_width(s) > LINE_DETECT_MAX_WIDTH_PX && !near_band(y, s))
            {
                if (y < MT9V03X_1_H / 2) { ++wide_rejects; continue; }
                int entry = limit(MT9V03X_1_W / 2, s.lo, s.hi);
                line_point_t center = {(uint16_t)entry, (uint16_t)y};
                /* 看不到入口时，孤立的双向横带无法确定来向，不凭空生成岔口。 */
                uint8_t mask = inspect_turn(image, center).exit_mask;
                if (!(mask & 5U) || mask == 5U) { ++wide_rejects; continue; }
                s.lo = s.hi = entry;
            }
            else if (!continues_up(image, y, s)) continue;
            if (radius >= 0 && abs(midpoint(s)-hint)>radius) continue;
            int score = radius >= 0 ? abs(midpoint(s)-hint) : 2 * abs(midpoint(s) - MT9V03X_1_W / 2);
            if (hint >= 0 && hint < MT9V03X_1_W && y >= MT9V03X_1_H - 1 - 2 * LINE_DETECT_ROW_STEP)
                score += limit(abs(midpoint(s) - hint), 0, 2 * LINE_SEARCH_RADIUS_PX);
            if (score < best) { best = score; *seed = s; }
        }
        if (best < 4 * MT9V03X_1_W) return y;
    }
    return -1;
}

/* 从入口逐像素走到检测框，不能直接使用框边上不相连的白线。 */
static int probe_exit_slope(gray_image_t image, line_point_t center, int direction, int slope, line_point_t *exit)
{
    int side = direction != 0;
    int along = side ? center.col : center.row;
    int origin = side ? center.row : center.col;
    int steps = side ? JUNCTION_BOX_HALF_WIDTH_PX : JUNCTION_BOX_HALF_HEIGHT_PX;
    int drift = side ? JUNCTION_BOX_HALF_HEIGHT_PX : JUNCTION_BOX_HALF_WIDTH_PX;
    span_t s = {origin, origin};
    for (int i = 1; ; ++i)
    {
        along += side ? direction : -1;
        int ref = side ? origin : limit(origin + slope * i / LINE_DETECT_ROW_STEP, 0, MT9V03X_1_W - 1);
        if (!next_span(image, side, along, s, ref, &s)) return 0;
        if (s.hi < ref - drift || s.lo > ref + drift) return 0;
        int wide = span_width(s) > LINE_DETECT_MAX_WIDTH_PX;
        if (s.lo < ref - drift) s.lo = ref - drift;
        if (s.hi > ref + drift) s.hi = ref + drift;
        if (i < steps) continue;
        if (!wide) break;
        /* 十字口的横带可能盖住检测框上沿，沿入口斜率预测窄区继续找直行出口。 */
        if (side || i >= steps + JUNCTION_BOX_HALF_HEIGHT_PX ||
            !trace_white(image, side, along, ref)) return 0;
        s.lo = s.hi = ref;
    }
    int across = midpoint(s);
    exit->col = (uint16_t)(side ? along : across);
    exit->row = (uint16_t)(side ? across : along);
    line_point_t check[(EXIT_VERIFY_PX + LINE_DETECT_ROW_STEP - 1) / LINE_DETECT_ROW_STEP];
    size_t n = line_trace_exit(image, *exit, direction, check, sizeof(check) / sizeof(check[0]));
    if (!n) return 0;
    line_point_t end = check[n - 1U];
    if (side && end.row > origin + JUNCTION_BOX_HALF_HEIGHT_PX) return 0;
    return abs((side ? end.col : end.row) - along) >= EXIT_VERIFY_PX;
}

static int probe_exit(gray_image_t image, line_point_t center, int direction, line_point_t *exit)
{
    return probe_exit_slope(image, center, direction, 0, exit);
}

static junction_result_t inspect_turn_slope(gray_image_t image, line_point_t center, int slope)
{
    junction_result_t j = {0};
    j.center = center;
    if (probe_exit(image, center, -1, &j.left)) j.exit_mask |= 1U;
    if (probe_exit_slope(image, center, 0, slope, &j.straight)) j.exit_mask |= 2U;
    if (probe_exit(image, center, 1, &j.right)) j.exit_mask |= 4U;
    /* 同一条斜线可能同时经过框的上边和侧边；若入口本身同向倾斜，优先保留直行出口。 */
    if (j.exit_mask & 2U)
    {
        if ((j.exit_mask & 1U) && j.straight.col - j.left.col < 10 &&
            j.left.row - j.straight.row < 8)
            j.exit_mask &= slope <= -2 ? ~1U : ~2U;
        if ((j.exit_mask & 4U) && j.right.col - j.straight.col < 10 &&
            j.right.row - j.straight.row < 8)
            j.exit_mask &= slope >= 2 ? ~4U : ~2U;
    }
    j.valid = j.exit_mask != 0U;
    return j;
}

static junction_result_t inspect_turn(gray_image_t image, line_point_t center)
{
    return inspect_turn_slope(image, center, 0);
}

static size_t detect_entry(gray_image_t image, line_point_t *out, size_t capacity, int hint, int radius)
{
    wide_rejects = 0U;
    candidate = (junction_result_t){0};
    span_t span;
    if (!capacity || !out || !image) return 0U;
    int y = seed_line(image, &span, hint, radius);
    if (y < 0) return 0U;
    int x = midpoint(span);
    out[0] = (line_point_t){(uint16_t)x, (uint16_t)y};
    size_t used = 1U;
    int shift = 0, gap = 0;
    while (used < capacity && y > 0)
    {
        int predict = x + shift * (gap + 1) / LINE_DETECT_ROW_STEP;
        span_t next;
        if (!next_span(image, 0, y - 1, span, predict, &next)) break;
        --y;
        ++gap;
        int widened = span_width(next) >= 2 * span_width(span);
        span = next;
        /* 在宽度过滤之前检查路口，单侧弯道走同一个出口追踪器。 */
        if (widened || span_width(span) > LINE_DETECT_MAX_WIDTH_PX)
        {
            int cx = limit(predict, span.lo, span.hi);
            if (abs(cx - x) > LINE_SEARCH_RADIUS_PX) break;
            line_point_t center = {(uint16_t)cx, (uint16_t)y};
            int entry_slope = shift;
            if (out[0].row > y)
            {
                int dy = (int)out[0].row - y;
                entry_slope = limit((cx - (int)out[0].col) * LINE_DETECT_ROW_STEP / dy,
                    -LINE_PREDICT_MAX_SHIFT_PX, LINE_PREDICT_MAX_SHIFT_PX);
            }
            junction_result_t j = inspect_turn_slope(image, center, entry_slope);
            if (j.exit_mask & (j.exit_mask - 1U))
            {
                candidate = j;
                break;
            }
            if (j.exit_mask == 1U || j.exit_mask == 4U)
            {
                /* 已锁定路口出口时，禁止沿冲突的单侧支路展开成普通弯道。 */
                if (locked_exit && j.exit_mask != locked_exit)
                {
                    candidate = j;
                    break;
                }
                int dir = j.exit_mask == 1U ? -1 : 1;
                line_point_t start = dir < 0 ? j.left : j.right;
                out[used++] = center;
                if (used == capacity) break;
                out[used++] = start;
                used += line_trace_exit(image, start, dir, out + used, capacity - used);
                /* 横向白带结束，只有找到继续向上的连接段才恢复按行扫描。 */
                line_point_t end = out[used - 1U];
                if (end.row > y + LINE_DETECT_ROW_STEP || used == capacity) break;
                line_point_t up;
                if (!probe_exit(image, end, 0, &up) || up.row >= y) break;
                out[used++] = up;
                x = up.col;
                y = up.row;
                span = (span_t){x, x};
                shift = gap = 0;
                continue;
            }
        }
        if (span_width(span) > LINE_DETECT_MAX_WIDTH_PX && (widened || !near_band(y, span)))
        {
            if (gap >= (LINE_MAX_MISSING_ROWS + 1) * LINE_DETECT_ROW_STEP) break;
            continue;
        }
        if (gap < LINE_DETECT_ROW_STEP) continue;
        int center = midpoint(span);
        if (abs(center - predict) > LINE_SEARCH_RADIUS_PX) break;
        shift = limit((center - x) * LINE_DETECT_ROW_STEP / gap,
            -LINE_PREDICT_MAX_SHIFT_PX, LINE_PREDICT_MAX_SHIFT_PX);
        x = center;
        gap = 0;
        out[used++] = (line_point_t){(uint16_t)x, (uint16_t)y};
    }
    return used;
}

/* ??????????????????????????????????? */
size_t line_detect_horizontal(gray_image_t image, line_point_t *out,
    size_t capacity, int hint, int direction)
{
    if (!image || !out || capacity < 3U || (direction != -1 && direction != 1))
        return 0U;
    int anchor = hint >= 0 && hint < MT9V03X_1_W ? hint : MT9V03X_1_W / 2;
    for (int row = MT9V03X_1_H - 1; row >= MT9V03X_1_H / 2; row -= LINE_DETECT_ROW_STEP)
    {
        for (int x = 0; x < MT9V03X_1_W; )
        {
            if (!trace_white(image, 0, row, x)) { ++x; continue; }
            span_t s = {x, x};
            while (++x < MT9V03X_1_W && trace_white(image, 0, row, x)) ++s.hi;
            if (span_width(s) <= 2 * LINE_DETECT_MAX_WIDTH_PX ||
                abs(limit(anchor, s.lo, s.hi) - anchor) > LINE_SEARCH_RADIUS_PX)
                continue;
            line_point_t center = {(uint16_t)limit(anchor, s.lo, s.hi), (uint16_t)row};
            line_point_t exit;
            if (!probe_exit(image, center, direction, &exit)) continue;
            out[0] = center;
            out[1] = exit;
            size_t n = 2U + line_trace_exit(image, exit, direction, out + 2, capacity - 2U);
            if (n < 4U) continue;
            candidate = (junction_result_t){0};
            return n;
        }
    }
    return 0U;
}

size_t line_detect_with_hint(gray_image_t image, line_point_t *out, size_t capacity, int hint)
{
    return detect_entry(image,out,capacity,hint,-1);
}
size_t line_detect_local(gray_image_t image, line_point_t *out, size_t capacity, int hint, int radius)
{
    return detect_entry(image,out,capacity,hint,radius);
}
size_t line_detect(gray_image_t image, line_point_t *out, size_t capacity)
{
    return line_detect_with_hint(image, out, capacity, -1);
}

uint8_t junction_detect(gray_image_t image)
{
    (void)image;
    junction_result = candidate;
    return junction_result.valid;
}

/* 直行时逐行向上扫，转向时逐列向左或向右扫。只跟踪与上一截面相连的亮段。 */
size_t line_trace_exit(uint8_t image[MT9V03X_1_H][MT9V03X_1_W],
    line_point_t start, int direction, line_point_t *out, size_t capacity)
{
    int sideways = direction != 0;
    int along = sideways ? start.col : start.row;
    int across = sideways ? start.row : start.col;
    int length = sideways ? MT9V03X_1_W : MT9V03X_1_H;
    int width = sideways ? MT9V03X_1_H : MT9V03X_1_W;
    int step = sideways ? direction : -1;
    int origin = along;
    size_t used = 0U;
    int pending = 0;
    line_point_t last = start;

    if (!image || !out || !capacity || direction < -1 || direction > 1 || along >= length || across >= width ||
        !trace_white(image, sideways, along, across))
        return 0U;

    for (along += step; along >= 0 && along < length && used < capacity; along += step)
    {
        int lo = across;
        int hi;
        /* 中心允许偏移一个像素以跟随斜线，遇到断点不跨到其他白线。 */
        if (!trace_white(image, sideways, along, lo))
        {
            if (lo > 0 && trace_white(image, sideways, along, lo - 1))
                --lo;
            else if (lo + 1 < width && trace_white(image, sideways, along, lo + 1))
                ++lo;
            else
                break;
        }
        hi = lo;
        while (lo > 0 && trace_white(image, sideways, along, lo - 1))
            --lo;
        while (hi + 1 < width && trace_white(image, sideways, along, hi + 1))
            ++hi;
        if (hi - lo + 1 > (int)LINE_DETECT_MAX_WIDTH_PX)
        {
            /* 近处的交叉白带可能超出检测框。保持出口方向，不能用整条横带的中点。 */
            if (used == 0U && pending == 0 &&
                abs(along - origin) <= JUNCTION_BOX_HALF_HEIGHT_PX &&
                trace_white(image, sideways, along, across))
                continue;
            break;
        }

        across = (lo + hi) / 2;
        last.col = (uint16_t)(sideways ? along : across);
        last.row = (uint16_t)(sideways ? across : along);
        if (++pending == LINE_DETECT_ROW_STEP)
        {
            out[used++] = last;
            pending = 0;
        }
    }
    if (pending && used < capacity)
        out[used++] = last;
    return used;
}
