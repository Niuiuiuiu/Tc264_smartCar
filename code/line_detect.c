#include <math.h>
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

static junction_result_t inspect_turn(gray_image_t image, line_point_t center);

/* 仅第一次允许全行寻找入口。历史参考只影响近端相近候选的排序。 */
static int seed_line(gray_image_t image, span_t *seed, int hint)
{
    for (int y = MT9V03X_1_H - 1; y >= 0; y -= LINE_DETECT_ROW_STEP)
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
            int score = 2 * abs(midpoint(s) - MT9V03X_1_W / 2);
            if (hint >= 0 && hint < MT9V03X_1_W && y >= MT9V03X_1_H - 1 - 2 * LINE_DETECT_ROW_STEP)
                score += limit(abs(midpoint(s) - hint), 0, 2 * LINE_SEARCH_RADIUS_PX);
            if (score < best) { best = score; *seed = s; }
        }
        if (best < 4 * MT9V03X_1_W) return y;
    }
    return -1;
}

/* 从入口逐像素走到检测框，不能直接使用框边上不相连的白线。 */
static int probe_exit(gray_image_t image, line_point_t center, int direction, line_point_t *exit)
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
        if (!next_span(image, side, along, s, origin, &s)) return 0;
        if (s.hi < origin - drift || s.lo > origin + drift) return 0;
        int wide = span_width(s) > LINE_DETECT_MAX_WIDTH_PX;
        if (s.lo < origin - drift) s.lo = origin - drift;
        if (s.hi > origin + drift) s.hi = origin + drift;
        if (i < steps) continue;
        if (!wide) break;
        /* 十字口的横带可能盖住检测框上沿，沿入口窄区继续找直行出口。 */
        if (side || i >= steps + JUNCTION_BOX_HALF_HEIGHT_PX ||
            !trace_white(image, side, along, origin)) return 0;
        s.lo = s.hi = origin;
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

static junction_result_t inspect_turn(gray_image_t image, line_point_t center)
{
    junction_result_t j = {0};
    j.center = center;
    if (probe_exit(image, center, -1, &j.left)) j.exit_mask |= 1U;
    if (probe_exit(image, center, 0, &j.straight)) j.exit_mask |= 2U;
    if (probe_exit(image, center, 1, &j.right)) j.exit_mask |= 4U;
    /* 同一条斜线可能同时经过框的上边和侧边。 */
    if (j.exit_mask & 2U)
    {
        if ((j.exit_mask & 1U) && j.straight.col - j.left.col < 10 &&
            j.left.row - j.straight.row < 8) j.exit_mask &= ~2U;
        if ((j.exit_mask & 4U) && j.right.col - j.straight.col < 10 &&
            j.right.row - j.straight.row < 8) j.exit_mask &= ~2U;
    }
    j.valid = j.exit_mask != 0U;
    return j;
}

static size_t trace_entry(gray_image_t image, line_point_t *out, size_t capacity,
                          int y, span_t span)
{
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
            junction_result_t j = inspect_turn(image, center);
            if (j.exit_mask & (j.exit_mask - 1U))
            {
                candidate = j;
                break;
            }
            if (j.exit_mask == 1U || j.exit_mask == 4U)
            {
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

size_t line_detect_with_hint(gray_image_t image, line_point_t *out, size_t capacity, int hint)
{
    wide_rejects = 0U;
    candidate = (junction_result_t){0};
    span_t span;
    if (!capacity || !out || !image) return 0U;
    int y = seed_line(image, &span, hint);
    if (y < 0) return 0U;
    return trace_entry(image, out, capacity, y, span);
}

/* 缩小范围可减少串线，过小会在急弯误停。优先 15 像素，外圈最多 30 像素。 */
#define ENTRY_LIMIT_PX 30

/* 路径输出会跳过宽带或转为横扫，因此单独逐行验证近端八连通性。
 * 遇到横向宽带只保留入口所在列，不把出口的中心当作下一帧入口。 */
static int sample_entry(gray_image_t image, int y, span_t span, line_history_t *sample, int extended)
{
    *sample = (line_history_t){0};
    int rows = 0;
    int x = midpoint(span);
    for (int row = y; row >= 0; --row)
    {
        int offset = MT9V03X_1_H - 1 - row;
        if (offset >= LINE_HISTORY_ROWS * LINE_DETECT_ROW_STEP) break;
        if (row != y)
        {
            span_t next;
            if (!next_span(image, 0, row, span, x, &next)) break;
            if (!near_band(row, next) ||
                (span_width(next) > LINE_DETECT_MAX_WIDTH_PX && span_width(next) >= 2 * span_width(span)))
            {
                if (x < next.lo || x > next.hi) break;
                next.lo = next.hi = x;
            }
            span = next;
            x = midpoint(span);
        }
        if (offset % LINE_DETECT_ROW_STEP) continue;
        int k = offset / LINE_DETECT_ROW_STEP;
        sample->col[k] = (int16_t)x;
        sample->valid_mask |= (uint16_t)(1U << k);
        /* 额外三行仅供急弯重搜，不能改变普通入口的有效行数。 */
        if (extended || k < 6) ++rows;
    }
    return rows;
}

/* 只比较同一图像行。用列偏差的变化量衡量两条线的方向差。 */
static float entry_score(const line_history_t *history, const line_history_t *sample,
                         int center, int *distance)
{
    int turn = history->turn && !history->lost_frames;
    int bound = turn ? 45 : ENTRY_LIMIT_PX;
    int n = 0, sum = 0, direction = 0, last = 0, previous = 0;
    for (int i = 0; i < (turn ? LINE_HISTORY_ROWS : 6); ++i)
    {
        if (!(history->valid_mask & sample->valid_mask & (1U << i))) continue;
        int delta = sample->col[i] - history->col[i];
        if (!n)
        {
            *distance = abs(delta);
            if (turn && *distance > ENTRY_LIMIT_PX &&
                (delta*history->shift <= 0 || abs(delta-history->shift)>ENTRY_LIMIT_PX))
                return -1.0f;
        }
        else direction += abs(delta - last) / (i - previous);
        previous = i;
        last = delta;
        sum += abs(delta);
        ++n;
    }
    if (n < 2 || *distance > bound || sum > n * bound ||
        (*distance > ENTRY_LIMIT_PX && direction > 8*(n-1))) return -1.0f;
    /* 位置和方向优先，画面中心只作弱参考。分数越小越可信。 */
    /* 急弯扩展区只接受同方向、连续多行匹配的候选。 */
    float prediction = turn && (*distance > ENTRY_LIMIT_PX || previous >= 6) ? 2.0f*abs(last-history->shift) : 0.0f;
    return prediction + 4.0f * sum / n + 2.0f * direction / (n - 1)
         + 0.5f * abs(center - MT9V03X_1_W / 2);
}

static size_t tracked_pass(gray_image_t image, line_point_t *out, size_t capacity,
                           const line_history_t *history, line_history_t *sample)
{
    wide_rejects = 0U;
    candidate = (junction_result_t){0};
    if (!image || !out || !capacity || !history || !sample) return 0U;
    *sample = (line_history_t){0};
    if (!history->valid_mask)
    {
        /* 首次启动采用原来的中心优先规则。 */
        span_t start;
        int y = seed_line(image, &start, -1);
        if (y < 0) return 0U;
        if (sample_entry(image, y, start, sample, 0) < 2) sample->valid_mask = 0U;
        return trace_entry(image, out, capacity, y, start);
    }

    /* 在最近的有效截面比较全部候选。只试走近端几行，最后仅发布胜出路径的路口。 */
    int fallback_y = -1;
    span_t fallback = {0};
    int turn = history->turn && !history->lost_frames;
    int bound = turn ? 45 : ENTRY_LIMIT_PX;
    for (int k = 0; k < (turn ? LINE_HISTORY_ROWS-1 : 5); ++k)
    {
        int y = MT9V03X_1_H - 1 - k * LINE_DETECT_ROW_STEP;
        float best = -1.0f;
        int best_ring = 2;
        int ambiguous = 0;
        span_t seed = {0};
        for (int x = 0; x < MT9V03X_1_W; )
        {
            if (!trace_white(image, 0, y, x)) { ++x; continue; }
            span_t s = {x,x};
            while (++x < MT9V03X_1_W && trace_white(image, 0, y, x)) ++s.hi;
            if (span_width(s) < (int)LINE_DETECT_MIN_WIDTH_PX) continue;
            int reference = history->valid_mask & (1U << k) ? history->col[k] : -1;
            if (!near_band(y, s))
            {
                /* 横带只在历史入口附近验证连通的侧向出口，不能用整段中点。 */
                int entry = limit(reference, s.lo, s.hi);
                if (reference < 0 || abs(entry - reference) > ENTRY_LIMIT_PX)
                {
                    ++wide_rejects;
                    continue;
                }
                line_point_t center = {(uint16_t)entry, (uint16_t)y};
                uint8_t mask = inspect_turn(image, center).exit_mask;
                if (!(mask & 5U) || mask == 5U) { ++wide_rejects; continue; }
                s.lo = s.hi = entry;
            }
            else if (reference >= 0 && abs(midpoint(s) - reference) > bound) continue;

            line_history_t trial;
            int rows = sample_entry(image, y, s, &trial, turn);
            int distance = 0;
            float score = entry_score(history, &trial, midpoint(s), &distance);
            /* 近处横带可能只剩一个入口点。只在连续跟踪且已验证连通转角时放行，
             * 不用单点重建历史，也不允许用它解除丢线停车。 */
            if (score < 0.0f && rows == 1 && !history->lost_frames && reference >= 0 &&
                abs(midpoint(s) - reference) <= ENTRY_LIMIT_PX)
            {
                line_point_t center = {(uint16_t)midpoint(s), (uint16_t)y};
                if (inspect_turn(image, center).exit_mask & 5U)
                {
                    distance = abs(midpoint(s) - reference);
                    score = 4.0f * distance;
                    rows = 1;
                }
            }
            if (score < 0.0f) continue;
            int ring = distance > LINE_ENTRY_NEAR_PX;
            if (turn && (distance > ENTRY_LIMIT_PX || k >= 5) && ring == best_ring && fabsf(score-best) < 10.0f)
                ambiguous = 1;
            if (ring < best_ring || (ring == best_ring && score < best))
            {
                if (ring < best_ring || score < best-10.0f) ambiguous = 0;
                best_ring = ring;
                best = score;
                seed = s;
                *sample = trial;
                if (rows < 2) sample->valid_mask = 0U;
            }
        }
        candidate = (junction_result_t){0};
        if (ambiguous) return 0U;
        if (best_ring == 0) return trace_entry(image, out, capacity, y, seed);
        if (best_ring == 1 && fallback_y < 0)
        {
            fallback_y = y;
            fallback = seed;
        }
    }
    if (fallback_y < 0) return 0U;
    if (sample_entry(image, fallback_y, fallback, sample, turn) < 2) sample->valid_mask = 0U;
    return trace_entry(image, out, capacity, fallback_y, fallback);
}

/* 保留正常搜索的优先级，只有原搜索无解时才尝试急弯扩展。 */
size_t line_detect_tracked(gray_image_t image, line_point_t *out, size_t capacity,
                           const line_history_t *history, line_history_t *sample)
{
#if LINE_FOLLOW_TURN_SEARCH_ENABLE
    if (history && history->turn && !history->lost_frames)
    {
        line_history_t normal = *history;
        normal.turn = 0U;
        size_t count = tracked_pass(image, out, capacity, &normal, sample);
        if (count) return count;
    }
#endif
    return tracked_pass(image, out, capacity, history, sample);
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
