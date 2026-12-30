#ifndef ROUTE_FILTER_H_INCLUDED
#define ROUTE_FILTER_H_INCLUDED

/* Private to line_follow_task.c. Filter the CPU0 snapshot only. */
#include <stdint.h>
#include <string.h>

#define RF_SPAN_CAP 512U
#if MT9V03X_1_W > 255 || MT9V03X_1_H > 255
#error Route filter requires 8-bit image coordinates
#endif

typedef struct {
    uint16_t parent, area;
    uint8_t y, lo, hi;
} rf_span_t;

/* Consecutive passes share workspace. No full-frame scratch or recursion. */
static union {
    uint8_t rows[3][MT9V03X_1_W];
    rf_span_t spans[RF_SPAN_CAP];
} rf_scratch;

static void rf_clean(void)
{
    unsigned y, x;
    for (y = 0U; y < MT9V03X_1_H; ++y) {
        uint8_t *p = rf_scratch.rows[y % 3U];
        const uint8_t *row = frame_copy[y];
        if (y == 0U || y + 1U == MT9V03X_1_H) {
            memcpy(p, row, MT9V03X_1_W);
        } else {
            const uint8_t *a = frame_copy[y - 1U], *b = frame_copy[y + 1U];
            int left = (a[0] > LINE_WHITE_THRESHOLD) + (row[0] > LINE_WHITE_THRESHOLD)
                     + (b[0] > LINE_WHITE_THRESHOLD);
            int mid = (a[1] > LINE_WHITE_THRESHOLD) + (row[1] > LINE_WHITE_THRESHOLD)
                    + (b[1] > LINE_WHITE_THRESHOLD);
            p[0] = row[0];
            p[MT9V03X_1_W - 1U] = row[MT9V03X_1_W - 1U];
            for (x = 1U; x + 1U < MT9V03X_1_W; ++x) {
                int right = (a[x + 1U] > LINE_WHITE_THRESHOLD)
                          + (row[x + 1U] > LINE_WHITE_THRESHOLD)
                          + (b[x + 1U] > LINE_WHITE_THRESHOLD);
                int count = left + mid + right;
                p[x] = count <= 2 ? 0U : (count >= 7 ? 255U : row[x]);
                left = mid;
                mid = right;
            }
        }
        /* Delay one row so the 3x3 window always reads original pixels. */
        if (y != 0U)
            memcpy(frame_copy[y - 1U], rf_scratch.rows[(y - 1U) % 3U], MT9V03X_1_W);
    }
}

static uint16_t rf_root(uint16_t i)
{
    rf_span_t *spans = rf_scratch.spans;
    while (spans[i].parent != i) {
        spans[i].parent = spans[spans[i].parent].parent;
        i = spans[i].parent;
    }
    return i;
}

static uint16_t rf_join(uint16_t a, uint16_t b)
{
    rf_span_t *spans = rf_scratch.spans;
    uint16_t other = rf_root(b);
    /* a is already the root of the current run. Merge by area. */
    if (a == other) return a;
    if (spans[a].area < spans[other].area) {
        uint16_t swap = a;
        a = other;
        other = swap;
    }
    spans[other].parent = a;
    spans[a].area = (uint16_t)(spans[a].area + spans[other].area);
    return a;
}

static void rf_components(void)
{
    rf_span_t *spans = rf_scratch.spans;
    uint16_t total = 0U, previous = 0U, largest = 0U, i;
    unsigned y;
    for (y = 0U; y < MT9V03X_1_H; ++y) {
        const uint8_t *row = frame_copy[y];
        uint16_t begin = total;
        unsigned x = 0U;
        while (x < MT9V03X_1_W) {
            unsigned lo;
            uint16_t root;
            while (x < MT9V03X_1_W && row[x] <= LINE_WHITE_THRESHOLD) ++x;
            if (x == MT9V03X_1_W) break;
            /* The scan does not modify pixels. Fall back to the cleaned frame. */
            if (total == RF_SPAN_CAP) return;
            lo = x;
            while (x < MT9V03X_1_W && row[x] > LINE_WHITE_THRESHOLD) ++x;
            root = total;
            spans[total].parent = total;
            spans[total].area = (uint16_t)(x - lo);
            spans[total].lo = (uint8_t)lo;
            spans[total].hi = (uint8_t)(x - 1U);
            spans[total].y = (uint8_t)y;
            ++total;
            /* x is one past the last pixel. Include diagonal contact. */
            while (previous < begin && spans[previous].hi + 1U < lo) ++previous;
            for (i = previous; i < begin && spans[i].lo <= x; ++i)
                root = rf_join(root, i);
            if (spans[root].area > largest) largest = spans[root].area;
        }
        previous = begin;
    }
    for (i = 0U; i < total; ++i) {
        const rf_span_t *s = &spans[i];
        unsigned area = spans[rf_root(i)].area;
        int keep = largest < 250U || area * 3U >= largest;
        memset(&frame_copy[s->y][s->lo], keep ? 255 : 0, s->hi - s->lo + 1U);
    }
}

static void route_filter_frame(uint8_t square_phase)
{
    rf_clean();
    if (square_phase == 1U) rf_components();
}

#endif
