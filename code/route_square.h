#ifndef ROUTE_SQUARE_H_INCLUDED
#define ROUTE_SQUARE_H_INCLUDED

/* Private to the CPU0 image task. Called once per complete frame, before
 * publishing the setpoint. Arm only on the approach after hexagon exit.
 * Ground x points forward, y left. All angles use radians and distances metres. */
#include <math.h>

enum {
    SQ_APPROACH = 0, SQ_LOOP = 1, SQ_SEARCH = 2, SQ_LOCKED = 3,
    SQ_FINISHED = 4, SQ_GUARD = 5
};

#define SQ_LOOP_LOOKAHEAD_M   0.160f
#define SQ_LOOP_SPEED_MPS     0.250f
#define SQ_EXIT_LOOKAHEAD_M   0.123f
#define SQ_EXIT_SPEED_MPS     0.218f
/* On the final straight the axle must reach the remembered cap plane.
 * The camera can lose the tape well before this happens. */
#define SQ_TAIL_ARM_M         0.200f
#define SQ_TAIL_MARGIN_M      0.032f
#define SQ_TAIL_SLANT_MAX_M   0.025f
#define SQ_TAIL_TIME_MS       900U
#define SQ_STUB_LENGTH_M      0.130f
#define SQ_MAX_CAPS           12U

/* High two route flag bits only on latched terminal EXIT_LOST. */
enum { SQ_LIMIT_TIME = 0x40, SQ_LIMIT_TRAVEL = 0x80, SQ_LIMIT_POSE = 0xc0 };

typedef struct {
    uint8_t phase, axis_hits, first_seen, crossed, confirm, mismatch, tail, predicted;
    float slope, offset, bar_x, entry_drift;
    uint16_t tracked, lost_frames;
    uint32_t last_seen_ms;
    float trip, turn;             /* Since first straight-through confirmation. */
    float dx, dy, angle, length;  /* Endpoint and white-strip tangent in car frame. */
    float missing;
    float bar_goal, tail_floor;   /* Encoder positions since square entry. */
    uint32_t bar_ms;
    float tail_budget;            /* Set once. A fleck cannot renew the budget. */
    float tail_prev_y, tail_pred_y; /* Last observation and current odometry prior. */
    float tail_lead;               /* One control period of travel, steering only. */
    uint8_t tail_seen, tail_review; /* Consecutive good frames; 0 unused, 1 pending, 2 spent. */
    float tail_trip;              /* Last centimetre of encoder progress. */
    uint32_t tail_ms, motion_ms;
    uint8_t return_bar, right_seen, tail_guard;
    uint32_t right_ms;
    float right_trip, right_turn;
    pure_pursuit_command_t right_cmd;
    line_follow_stop_reason_t stop_reason;
} sq_state_t;

typedef struct {
    float x, y, angle, length, error;
    uint8_t support;
} sq_tip_t;

static sq_state_t sq_state;

static void route_square_reset(void)
{
    sq_state = (sq_state_t){0};
    sq_state.length = SQ_STUB_LENGTH_M;
}

static uint8_t route_square_phase(void)
{
    return sq_state.phase;
}

static float route_square_trip(void)
{
    return sq_state.trip;
}

/* Negative means outside the camera. Out-of-view samples cannot prove a gap. */
static int sq_pixel(float x, float y)
{
    float u, v;
    if (x < .045f || ipm_ground_to_uv(x, y, &u, &v) != IPM_OK ||
        !(u >= 0 && u <= MT9V03X_1_W - 1 && v >= 0 && v <= MT9V03X_1_H - 1))
        return -1;
    return frame_copy[(int)(v + .5f)][(int)(u + .5f)] > LINE_WHITE_THRESHOLD;
}

static void sq_stop(line_follow_setpoint_t *next, line_follow_stop_reason_t reason)
{
    sq_state.phase = reason == STOP_FINISH ? SQ_FINISHED : SQ_GUARD;
    sq_state.stop_reason = reason;
    next->status = PURE_PURSUIT_STOP;
    next->diag.status = PURE_PURSUIT_STOP;
    next->command = (pure_pursuit_command_t){0};
    next->diag.reason = reason;
}

/* Shared by measured targets on the ordinary track and locked sections. */
static pure_pursuit_command_t route_aim(float vel, float ax, float ay)
{
    float curvature = 2.0f * ay / (ax * ax + ay * ay);
    if (fabsf(curvature) > 0.0f)
        vel = fminf(vel, pursuit_cfg.max_omega_radps / fabsf(curvature));
    return (pure_pursuit_command_t){vel, vel * curvature, ax, ay};
}

static void sq_steer(line_follow_setpoint_t *next, float vel, float ax, float ay)
{
    next->command = route_aim(vel,ax,ay);
    next->status = PURE_PURSUIT_JUNCTION;
    next->diag.status = PURE_PURSUIT_JUNCTION;
    next->diag.locked_exit = PURE_PURSUIT_EXIT_STRAIGHT;
    next->diag.reason = STOP_NONE;
}

/* From the instant the map hands over, the crossing is a straight lane.
 * Keep ownership until the axle has passed the transverse strip by 5 cm. */
static uint8_t route_square_entry_active(void)
{
    return sq_state.phase == SQ_APPROACH || (sq_state.phase == SQ_LOOP && !sq_state.crossed);
}

/* Keep one narrow tape centre per image row. A transverse bar is wide,
 * and the parallel side of the square is outside the incoming corridor.
 * Use both IPM endpoints, since image rows are not level on the ground. */
static int sq_lane_points(ipm_ground_point_t *pts, float m, float b, uint8_t have)
{
    int count = 0;
    for (int row = 116; row >= 31; row -= 5)
    {
        float best = 1.0f;
        for (int u = 0; u < (int)MT9V03X_1_W;)
        {
            if (frame_copy[row][u] <= LINE_WHITE_THRESHOLD) { ++u; continue; }
            int start = u;
            while (u < (int)MT9V03X_1_W && frame_copy[row][u] > LINE_WHITE_THRESHOLD)
                ++u;
            if (!start || u == (int)MT9V03X_1_W || u - start < 3 || u - start > 32)
                continue;
            ipm_ground_point_t p, q;
            if (ipm_uv_to_ground((float)start, (float)row, &p) != IPM_OK ||
                ipm_uv_to_ground((float)(u - 1), (float)row, &q) != IPM_OK)
                continue;
            float width = p.y - q.y;
            if (width < .008f || width > .046f) continue;
            float x = .5f * (p.x + q.x), y = .5f * (p.y + q.y);
            float d = fabsf(y - (m*x + b));
            if (d >= best || d > (have ? .048f + .14f*x : .065f + .55f*x))
                continue;
            pts[count] = (ipm_ground_point_t){x,y};
            best = d;
        }
        if (best < 1.0f) ++count;
    }
    return count;
}

/* Hypotheses must start on the approach, not on a distant branch. Fit the
 * supported centres y=m*x+b again with least squares, ignoring outliers. */
static int sq_fit_lane_limit(float *m, float *b, float *far_x, uint8_t have, float max_offset)
{
    ipm_ground_point_t p[18];
    int n = sq_lane_points(p, *m, *b, have), votes = 0;
    float slope = 0, offset = 0, score = 0;
    for (int i = 0; i < n && p[i].x < .18f; ++i)
    {
        for (int j = n - 1; j > i; --j)
        {
            float dx = p[j].x - p[i].x;
            if (dx < .060f) continue;
            float a = (p[j].y - p[i].y)/dx, c = p[i].y - a*p[i].x;
            if (fabsf(a) > .78f || fabsf(c) > max_offset ||
                (have && fabsf(a - *m) > .43f)) continue;
            int support = 0;
            float cost = 0;
            for (int k = 0; k < n; ++k)
            {
                float err = fabsf(p[k].y - (a*p[k].x + c));
                if (err < .013f) { ++support; cost += err; }
            }
            float s = (float)support - 5.0f*cost;
            if (s > score)
            {
                score = s;
                votes = support;
                slope = a;
                offset = c;
            }
        }
    }
    if (votes < 5) return 0;
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    *far_x = 0;
    for (int i = 0; i < n; ++i)
    {
        float x = p[i].x, y = p[i].y;
        if (fabsf(y - (slope*x + offset)) >= .013f) continue;
        sx += x; sy += y; sxx += x*x; sxy += x*y;
        if (x > *far_x) *far_x = x;
    }
    float det = votes*sxx - sx*sx;
    if (det < .001f) return 0;
    *m = (votes*sxy - sx*sy)/det;
    *b = (sy - *m*sx)/votes;
    return votes;
}

static int sq_fit_lane(float *m, float *b, float *far_x, uint8_t have)
{
    return sq_fit_lane_limit(m, b, far_x, have, .085f);
}

/* Check for an actual crossbar normal to the fitted line. In particular,
 * the first right corner has no straight continuation and only one arm.
 * The generic detector, mask and suggested turn are deliberately unused. */
static float sq_measure_bar(float m, float b, float far_x, uint8_t returning)
{
    float co = 1.0f/sqrtf(1.0f + m*m), si = m*co;
    float sum = 0;
    int count = 0;
    for (int i = 0; i < 41; ++i)
    {
        float x = .090f + .005f*i, y = m*x+b;
        /* The entry must continue past the crossing. On the return the
         * short strip can be invisible, but the approach must reach the bar. */
        if (returning)
        {
            if (x > .155f || x > far_x + .035f) break;
        }
        else
        {
            if (x + .040f > far_x) break;
            if (sq_state.first_seen && fabsf(x - sq_state.bar_x) > .048f) continue;
        }
        if (sq_pixel(x,y) != 1) continue;
        int left = 0, right = 0;
        for (int j = 0; j < 3; ++j)
        {
            float d = .035f + .018f*j;
            left += sq_pixel(x - si*d, y + co*d) == 1;
            right += sq_pixel(x + si*d, y - co*d) == 1;
        }
        if (left && right && left + right >= 4)
        {
            sum += x;
            ++count;
        }
    }
    return count >= 2 ? sum/count : -1.0f;
}

static float sq_crossbar(float m, float b, float far_x)
{
    return sq_measure_bar(m,b,far_x,0U);
}

/* A cropped or laterally offset strip may be too short for a full fit.
 * Keep the prior heading and accept only narrow centres along its corridor. */
static int sq_partial_axis(float m, float *b)
{
    ipm_ground_point_t p[18];
    int n = sq_lane_points(p, m, *b, 1U), used = 0;
    float lo = 1.0f, hi = 0.0f, sum = 0.0f;
    for (int i = 0; i < n; ++i)
    {
        float x = p[i].x, err = p[i].y - (m*x + *b);
        if (x > .255f || fabsf(err) > .026f) continue;
        lo = fminf(lo,x);
        hi = fmaxf(hi,x);
        sum += err;
        ++used;
    }
    if (used < 4 || lo > .14f || hi-lo < .040f) return 0;
    *b += fminf(.006f, fmaxf(-.006f, .5f*sum/used));
    return 1;
}

static void sq_enter(line_follow_setpoint_t *next, float ds, float da, uint32_t now_ms)
{
    /* A weak fit never advances the crossing or releases the entry lock. */
    float co = cosf(da), si = sinf(da);
    float m = sq_state.slope, b = sq_state.offset, far_x;
    float denom = co + m*si;
    uint8_t have = (sq_state.axis_hits || sq_state.predicted) && denom > .6f;
    uint8_t recent = sq_state.axis_hits && !sq_state.lost_frames;
    sq_state.predicted = 0U;
    if (have)
    {
        b = (b + m*ds)/denom;
        m = (m*co - si)/denom;
    }
    else m = b = 0;
    sq_state.axis_hits = (uint8_t)sq_fit_lane(&m, &b, &far_x, have);
    if (sq_state.first_seen) sq_state.bar_x -= ds;
    if (!sq_state.axis_hits)
    {
        if (sq_state.first_seen == 1U) sq_state.first_seen = 0U;
        sq_state.entry_drift += fabsf(ds);
        if (have && now_ms - sq_state.last_seen_ms <= 100U &&
            sq_state.entry_drift <= .036f && fabsf(da) < .16f && fabsf(m) < .72f)
        {
            int support = 0;
            for (int k=0; k<7; ++k)
            {
                float x=.080f + k*.016f;
                support += sq_pixel(x,m*x+b) == 1;
            }
            if ((recent && support >= 5 && now_ms - sq_state.last_seen_ms <= 40U &&
                 fabsf(ds) <= .013f) || sq_partial_axis(m, &b))
            {
                sq_state.predicted = 1U;
                sq_state.slope = m;
                sq_state.offset = b;
                sq_steer(next,SQ_LOOP_SPEED_MPS,.16f,m*.16f+b);
                return;
            }
        }
        next->command = (pure_pursuit_command_t){0};
        next->status = PURE_PURSUIT_STOP;
        next->diag.status = PURE_PURSUIT_STOP;
        next->diag.reason = STOP_NO_LINE;
        next->diag.locked_exit = PURE_PURSUIT_EXIT_STRAIGHT;
        if (sq_state.lost_frames == 0U) sq_state.last_seen_ms = now_ms;
        ++sq_state.lost_frames;
        if (now_ms - sq_state.last_seen_ms >= 180U) sq_stop(next, STOP_NO_LINE);
        return;
    }
    sq_state.entry_drift = 0.0f;
    sq_state.lost_frames = 0U;
    sq_state.last_seen_ms = now_ms;
    sq_state.slope = m;
    sq_state.offset = b;
    if (sq_state.phase == SQ_APPROACH)
    {
        float x = sq_crossbar(m, b, far_x);
        if (x > 0)
        {
            sq_state.bar_x = x;
            if (sq_state.first_seen < 2U) ++sq_state.first_seen;
        }
        else if (sq_state.first_seen < 2U)
            sq_state.first_seen = 0U;
        if (sq_state.first_seen >= 2U && x > 0 && x < .16f)
        {
            sq_state.phase = SQ_LOOP;
            sq_state.trip = 0.0f;
            sq_state.turn = 0.0f;
        }
    }
    else
    {
        /* Correct the estimated crossing distance until the bar leaves
         * the bottom of the picture. Encoders then cover the blind area. */
        if (sq_state.bar_x > .070f)
        {
            float x = sq_crossbar(m, b, far_x);
            if (x > 0) sq_state.bar_x = x;
        }
        if (sq_state.trip >= .185f && sq_state.bar_x <= -.050f && far_x >= .135f)
            sq_state.crossed = 1U;
    }
    float x = fminf(far_x, sq_state.phase == SQ_APPROACH || sq_state.bar_x > .10f ? .205f : .16f);
    sq_steer(next, SQ_LOOP_SPEED_MPS, x, m*x+b);
}

/* A tight clockwise corner can fit entirely inside the preview circle.
 * Its farthest radial point may then be on the incoming (left) arm.
 * Follow the connected outgoing arm only when both sides of the bend
 * are in the measured trace. Never extend it into a junction or a gap. */
static uint8_t sq_right_bend(const line_follow_setpoint_t *next,
                             pure_pursuit_command_t *cmd)
{
    unsigned n = next->diag.pixel_count;
    if (n > next->diag.ground_count) n = next->diag.ground_count;
    if (n < 8U || next->diag.exit_mask || !sq_state.crossed) return 0U;
    const ipm_ground_point_t *p = ground_path;
    unsigned top = 0U;
    for (unsigned i = 0; i < n; ++i)
    {
        if (p[i].x*p[i].x + p[i].y*p[i].y >= SQ_LOOP_LOOKAHEAD_M*SQ_LOOP_LOOKAHEAD_M)
            return 0U; /* Normal pure pursuit has an intersection. */
        if (p[i].x > p[top].x) top = i;
        if (i)
        {
            float dx = p[i].x - p[i-1U].x, dy = p[i].y - p[i-1U].y;
            if (dy > .012f || dx*dx + dy*dy > .042f*.042f) return 0U;
        }
    }
    if (top < 2U || top+3U >= n || p[top].x - p[0].x < .018f ||
        p[top].x - p[n-1U].x < .014f || p[0].y - p[top].y < .023f ||
        p[top].y - p[n-1U].y < .042f || p[n-1U].y > -.025f)
        return 0U;

    /* Aim down the outgoing tape, without chasing the cropped bottom edge. */
    float target_y = fminf(-.055f, p[top].y - .048f);
    unsigned best = top;
    for (unsigned i = top+1U; i < n; ++i)
    {
        if (points[i].row >= MT9V03X_1_H-1U || p[i].x < .065f || p[i].y > -.022f)
            continue;
        if (best == top || fabsf(p[i].y-target_y) < fabsf(p[best].y-target_y))
            best = i;
    }
    if (best == top || sq_pixel(p[best].x,p[best].y) != 1) return 0U;
    *cmd = route_aim(SQ_LOOP_SPEED_MPS,p[best].x,p[best].y);
    return 1U;
}

/* On the last right angle, the inbound edge can intersect the preview
 * circle before the corner. Prefer the connected right arm, then bridge
 * only a short crop at the bottom of the image using measured motion. */
static uint8_t sq_last_right(line_follow_setpoint_t *next, uint32_t now)
{
    if (!sq_state.crossed || sq_state.trip < .46f || sq_state.turn > -2.55f ||
        sq_state.turn < -4.65f || next->diag.exit_mask || next->diag.junction_x_m > 0 ||
        sq_state.confirm)
    {
        sq_state.right_seen=0U;
        return 0U;
    }
    unsigned n=next->diag.pixel_count;
    if (n>next->diag.ground_count) n=next->diag.ground_count;
    int best=-1;
    float score=1.0f;
    if (n>=6U && ground_path[0].x < .105f)
    {
        const ipm_ground_point_t *p=ground_path;
        for (unsigned i=1U; i<n; ++i)
        {
            float dx=p[i].x-p[i-1].x, dy=p[i].y-p[i-1].y;
            if (dy>.012f || dx*dx+dy*dy>.042f*.042f) break;
            if (i<4U || p[0].y-p[i].y<.054f || p[i].x<.064f ||
                p[i].x>.175f || p[i].y>-.021f || p[i].y<-.110f ||
                p[i].x-p[i-3].x>.014f || p[i-3].y-p[i].y<.022f) continue;
            float d=fabsf(p[i].y+.065f);
            if (d<score && sq_pixel(p[i].x,p[i].y)==1) {best=(int)i; score=d;}
        }
    }
    if (best>=0)
    {
        sq_state.right_cmd=route_aim(SQ_LOOP_SPEED_MPS,ground_path[best].x,ground_path[best].y);
        sq_state.right_seen=1U;
        sq_state.right_ms=now;
        sq_state.right_trip=sq_state.trip;
        sq_state.right_turn=sq_state.turn;
    }
    else if (!sq_state.right_seen || now-sq_state.right_ms>160U ||
             fabsf(sq_state.trip-sq_state.right_trip)>.035f ||
             fabsf(sq_state.turn-sq_state.right_turn)>.55f ||
             (n>=5U && ground_path[n-1U].x>.145f))
    {
        sq_state.right_seen=0U;
        return 0U;
    }
    next->command=sq_state.right_cmd;
    next->status=PURE_PURSUIT_TRACK;
    next->diag.reason=STOP_NONE;
    next->diag.jump_state=0U;
    next->diag.locked_exit=0U;
    return 1U;
}

/* Ordinary corner tracking is available only after the crossing. */
static void sq_loop(line_follow_setpoint_t *next)
{
    if (next->status != PURE_PURSUIT_STOP && next->diag.ground_count >= 2U)
    {
        pure_pursuit_command_t cmd = {0};
        pure_pursuit_config_t cfg = pursuit_cfg;
        pure_pursuit_state_t local = {0};
        cfg.cruise_speed_mps = cfg.junction_speed_mps = SQ_LOOP_SPEED_MPS;
        cfg.lookahead_m = SQ_LOOP_LOOKAHEAD_M;
        if (sq_right_bend(next, &cmd) ||
            pure_pursuit_update(&local, &cfg, ground_path, next->diag.ground_count, NULL, &cmd))
            next->command = cmd;
    }
}

/* The terminal strip is about half a square side. Seek the white run behind
 * its cap, a gap beyond it and a transverse bar 9..18 cm behind it.
 * Precompute the 24 directions (-75 to +40 degrees, 5-degree increments). */
static void sq_score_cap(float x, float y, sq_tip_t *best)
{
    static const float axes[][2] = {
        { 0.2588190734f, -0.9659258127f},
        { 0.3420201540f, -0.9396926165f},
        { 0.4226182401f, -0.9063078165f},
        { 0.4999999702f, -0.8660254478f},
        { 0.5735764503f, -0.8191520572f},
        { 0.6427876353f, -0.7660444379f},
        { 0.7071067691f, -0.7071067691f},
        { 0.7660444379f, -0.6427875757f},
        { 0.8191520572f, -0.5735764503f},
        { 0.8660253882f, -0.5000000000f},
        { 0.9063077569f, -0.4226182699f},
        { 0.9396926165f, -0.3420201242f},
        { 0.9659258127f, -0.2588190436f},
        { 0.9848077297f, -0.1736481786f},
        { 0.9961947203f, -0.0871557370f},
        { 1.0000000000f,  0.0000000000f},
        { 0.9961947203f,  0.0871557370f},
        { 0.9848077297f,  0.1736481786f},
        { 0.9659258127f,  0.2588190436f},
        { 0.9396926165f,  0.3420201242f},
        { 0.9063077569f,  0.4226182699f},
        { 0.8660253882f,  0.5000000000f},
        { 0.8191520572f,  0.5735764503f},
        { 0.7660444379f,  0.6427875757f},
    };
    float bearing = atan2f(y, x);
    for (int i = 0; i < (int)(sizeof(axes) / sizeof(axes[0])); ++i)
    {
        float angle = (5 * i - 75) * .0174532925f;
        float co = axes[i][0], si = axes[i][1];
        if (sq_pixel(x + .026f * co, y + .026f * si) != 0 ||
            sq_pixel(x + .042f * co, y + .042f * si) != 0)
            continue;
        int n = 0;
        for (int j = 1; j <= 5; ++j)
            n += sq_pixel(x - j * .018f * co, y - j * .018f * si) == 1;
        if (n < 4)
            continue;
        for (int j = 9; j <= 18; ++j)
        {
            float length = .01f * j;
            float bx = x - length * co, by = y - length * si;
            if (sq_pixel(bx, by) != 1)
                continue;
            int v0 = sq_pixel(bx - si * .04f, by + co * .04f);
            int v1 = sq_pixel(bx - si * .07f, by + co * .07f);
            int v2 = sq_pixel(bx + si * .04f, by - co * .04f);
            int v3 = sq_pixel(bx + si * .07f, by - co * .07f);
            int nv = (v0 == 1) + (v1 == 1) + (v2 == 1) + (v3 == 1);
            if (nv < 2 || (nv < 3 && v0 >= 0 && v2 >= 0))
                continue;
            /* The right arm can leave the bottom of the image during
             * the last clockwise turn. Require a full, narrow stub with
             * its own end, plus an uninterrupted long left arm. A dark
             * right arm that is actually in view cannot use this test. */
            if (nv == 2)
            {
                if (fabsf(sq_state.turn + angle + 4.712389f) > .70f) continue;
                if (v0 == 1 && v1 == 1 && v2 < 0 && v3 < 0)
                {
                    if (!sq_state.crossed || sq_state.phase != SQ_SEARCH ||
                        sq_state.trip < .55f || sq_state.turn > -3.75f ||
                        n != 5 || j < 11 || j > 15 || fabsf(angle-bearing) > .35f ||
                        sq_pixel(bx-si*.100f,by+co*.100f) != 1 ||
                        sq_pixel(bx-si*.140f,by+co*.140f) != 1)
                        continue;
                    float mx=x-.050f*co, my=y-.050f*si;
                    if (sq_pixel(mx-.031f*si,my+.031f*co) != 0 ||
                        sq_pixel(mx+.031f*si,my-.031f*co) != 0)
                        continue;
                }
                else if ((v0 != 1 && v1 != 1) || (v2 != 1 && v3 != 1)) continue;
            }
            float err = .5f * (5 - n) + .4f * (4 - nv) +
                        5.0f * fabsf(length - SQ_STUB_LENGTH_M) + .4f * fabsf(angle - bearing);
            if (err < best->error)
                *best = (sq_tip_t){x, y, angle, length, err, (uint8_t)nv};
        }
    }
}

/* Sweep five samples across the centre of the predicted strip. Require
 * repeated white cross sections followed by two empty ones. This avoids
 * advancing the stop point to specular flecks beyond the tape end. */
static sq_tip_t sq_scan_core(float co, float si, float dx, float dy)
{
    int run = 0, gap = 0;
    float last = 0.0f;
    for (int j = -24; j <= 14; ++j)
    {
        float t = .002f * j;
        int hits = 0, valid = 0;
        for (int k = -2; k <= 2; ++k)
        {
            float b = .003f * k;
            int h = sq_pixel(dx + t * co - b * si, dy + t * si + b * co);
            hits += h == 1;
            valid += h >= 0;
        }
        if (valid < 4)
            continue;
        if (hits >= 3)
        {
            ++run;
            last = t;
            gap = 0;
        }
        else if (run >= 3 && ++gap >= 2)
        {
            float s = last + .001f;
            if (s >= -.035f && s <= .018f)
                return (sq_tip_t){dx + s * co, dy + s * si,
                                  sq_state.angle, sq_state.length, fabsf(s), 1U};
            break;
        }
        else if (run < 3)
            run = 0;
    }
    return (sq_tip_t){0};
}

/* During search score competing caps. Once locked, only refine or reacquire
 * the predicted cap. Never open another branch search from SQ_LOCKED. */
static sq_tip_t sq_find_tip(void)
{
    sq_tip_t best = {0};
    uint8_t locked = sq_state.phase == SQ_LOCKED;
    float co = locked ? cosf(sq_state.angle) : 1.0f;
    float si = locked ? sinf(sq_state.angle) : 0.0f;
    if (locked && sq_state.tracked >= 4U && sq_state.dx < .32f)
    {
        best = sq_scan_core(co, si, sq_state.dx, sq_state.dy);
        if (best.support || sq_state.dx <= .080f)
            return best;
    }

    best.error = 100.0f;
    unsigned caps = 0U;
    for (int r = 16; r < (int)MT9V03X_1_H - 2; ++r)
    {
        for (int p = 1; p < (int)MT9V03X_1_W - 1;)
        {
            if (frame_copy[r][p] <= LINE_WHITE_THRESHOLD)
            {
                ++p;
                continue;
            }
            int u = p;
            while (p < (int)MT9V03X_1_W && frame_copy[r][p] > LINE_WHITE_THRESHOLD)
                ++p;
            if (p >= (int)MT9V03X_1_W - 1 || u <= 1 || p - u > 27)
                continue;
            if (!locked && (u < 8 || p > (int)MT9V03X_1_W - 8))
                continue;
            int b = u - 1;
            while (b <= p && frame_copy[r - 1][b] <= LINE_WHITE_THRESHOLD)
                ++b;
            if (b <= p)
                continue;
            ipm_ground_point_t q;
            if (ipm_uv_to_ground((u + p - 1) * .5f, (float)r, &q) != IPM_OK)
                continue;
            float x = q.x, y = q.y;
            if (x > .43f || fabsf(y) > .29f)
                continue;

            if (locked)
            {
                float ex = x - sq_state.dx, ey = y - sq_state.dy;
                float error_sq = ex * ex + ey * ey;
                if (error_sq > .047f * .047f || error_sq >= best.error)
                    continue;
                if (sq_pixel(x + .024f * co, y + .024f * si) != 0 ||
                    sq_pixel(x - .018f * co, y - .018f * si) == 0)
                    continue;
                best = (sq_tip_t){x, y, sq_state.angle, sq_state.length, error_sq, 1U};
            }
            else if (x >= .103f)
            {
                /* Bound the costly angular search on speckled frames. */
                if (++caps > SQ_MAX_CAPS)
                    return (sq_tip_t){0};
                sq_score_cap(x, y, &best);
            }
        }
    }
    return best;
}

/* Fit a local line to centres of transverse cuts. Reject excessively wide
 * or disconnected cuts, e.g. where the two strips intersect. */
static void sq_refine_axis(void)
{
    float co = cosf(sq_state.angle), si = sinf(sq_state.angle);
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    int n = 0;
    for (int j = 1; j <= 8; ++j)
    {
        float f = -(.013f + .009f * j);
        if (-f > sq_state.length - .026f)
            break;
        float x = sq_state.dx + f * co, y = sq_state.dy + f * si;
        int start = 16, end = -16, count = 0;
        for (int i = -14; i <= 14; ++i)
        {
            float g = .0025f * i;
            if (sq_pixel(x - si * g, y + co * g) == 1)
            {
                if (start > i)
                    start = i;
                end = i;
                ++count;
            }
        }
        if (count < 4 || count > 18 || start <= -14 || end >= 14 || end - start + 1 > count + 1)
            continue;
        float mid = .00125f * (start + end);
        sx += f;
        sy += mid;
        sxx += f * f;
        sxy += f * mid;
        ++n;
    }
    float det = sxx * n - sx * sx;
    if (n >= 4 && det > .00045f)
    {
        float slope = (n * sxy - sx * sy) / det;
        if (fabsf(slope) < .36f)
        {
            float mid = (sy - slope * sx) / n;
            float gain = sq_state.tracked < 3U ? 1.0f : .42f;
            sq_state.dx -= si * mid * gain;
            sq_state.dy += co * mid * gain;
            sq_state.angle += atanf(slope) * gain;
        }
    }
}

static void sq_predict(float ds_m, float dtheta_rad)
{
    float co = cosf(dtheta_rad), si = sinf(dtheta_rad);
    float old_x = sq_state.dx - ds_m * cosf(.5f * dtheta_rad);
    float old_y = sq_state.dy - ds_m * sinf(.5f * dtheta_rad);
    sq_state.dx = old_x * co + old_y * si;
    sq_state.dy = -old_x * si + old_y * co;
    sq_state.angle -= dtheta_rad;
}

/* A missing cap is not a landmark. After three right turns, the second
 * crossing itself can locate the end using the mapped short-strip length.
 * Both transverse arms, the incoming strip and two consistent frames are
 * required. A single right bend or the first crossing cannot arm this. */
static sq_tip_t sq_return_tip(void)
{
    sq_tip_t none = {0};
    if ((sq_state.phase != SQ_SEARCH && sq_state.phase != SQ_LOCKED) ||
        !sq_state.crossed || sq_state.tail ||
        sq_state.trip < .62f || sq_state.trip > 1.15f ||
        sq_state.turn > -3.90f || sq_state.turn < -5.70f)
        return none;
    float m=0.0f, b=0.0f, far=0.0f;
    if (sq_fit_lane_limit(&m,&b,&far,0U,.105f) < 6 || fabsf(m) > .70f)
        return none;
    float angle=atanf(m);
    /* After a confirmed lock we can check the measured direction against
     * the tracked axis instead of accumulated yaw alone. */
    if (sq_state.phase == SQ_LOCKED)
    {
        if (fabsf(angle-sq_state.angle)>.36f) return none;
    }
    else if (fabsf(sq_state.turn + angle + 4.712389f) > .83f) return none;
    float x=sq_measure_bar(m,b,far,1U);
    if (x < .090f) return none;
    float y=m*x+b, co=cosf(angle), si=sinf(angle);
    float length=route_map[46].s-route_map[45].s;
    float dx=x+length*co, dy=y+length*si;
    if (fabsf(y) > .075f || fabsf(dy) > .060f ||
        sq_pixel(dx+.045f*co,dy+.045f*si) == 1)
        return none;
    return (sq_tip_t){dx,dy,angle,length,0.0f,1U};
}

/* Independently check the return crossing while the visual cap is locked.
 * bar.x already includes the projection of the mapped 126 mm short leg.
 * Compare in encoder coordinates, so approaching the bar cannot add the
 * short leg a second time. Two agreeing views fix the goal once. */
static uint8_t sq_check_return_distance(uint8_t seen, uint32_t now_ms)
{
    if (sq_state.tail || sq_state.return_bar || sq_state.tail_floor>0.0f ||
        sq_state.tracked<2U || sq_state.dx>.31f)
        return seen;

    sq_tip_t bar=sq_return_tip();
    float ex=bar.x-sq_state.dx, ey=bar.y-sq_state.dy;
    float goal=sq_state.trip+bar.x;
    uint8_t paired=sq_state.bar_goal>0.0f && now_ms-sq_state.bar_ms<=100U &&
                   fabsf(goal-sq_state.bar_goal)<.035f;
    sq_state.bar_goal=0.0f;
    if (!bar.support || ex*ex+ey*ey > .075f*.075f) return seen;

    if (!seen)
    {
        /* Even a confirmed bar is not a fresh cap. Check the actual
         * white-to-dark edge at the independently predicted endpoint. */
        if (!paired || sq_state.lost_frames!=1U) return 0U;
        sq_tip_t edge=sq_scan_core(cosf(bar.angle),sinf(bar.angle),bar.x,bar.y);
        if (!edge.support) return 0U;
        sq_state.dx=edge.x;
        sq_state.dy=edge.y;
        sq_state.angle=bar.angle;
        sq_state.lost_frames=0U;
        sq_state.missing=0.0f;
        sq_state.last_seen_ms=now_ms;
    }
    else if (ex*ex+ey*ey > .040f*.040f) return seen;
    if (paired)
        sq_state.tail_floor=fminf(goal,sq_state.trip+sq_state.dx+.020f);
    sq_state.bar_goal=goal;
    sq_state.bar_ms=now_ms;
    return 1U;
}

static void sq_start_tail(uint32_t now_ms)
{
    sq_state.tail = 1U;
    sq_state.tail_pred_y = 1.0f; /* No valid pre-fusion sample on the arming frame. */
    sq_state.tail_lead = 0.0f;
    sq_state.tail_seen = sq_state.tail_review = 0U;
    sq_state.motion_ms = sq_state.tail_ms = now_ms;
    sq_state.tail_trip = sq_state.trip;
    sq_state.tail_budget = sq_state.dx + SQ_TAIL_MARGIN_M;
    /* The forward projection is shorter than travel along a tilted
     * strip. Allow for it once, only on an observed approach. This is a
     * ceiling, never a request to drive past the measured endpoint. */
    if (!sq_state.return_bar && !sq_state.lost_frames && sq_state.tracked>=4U &&
        sq_state.dy*sq_state.angle>0.0f && fabsf(sq_state.angle)<=.70f)
    {
        float along=sq_state.dx/cosf(sq_state.angle);
        sq_state.tail_budget+=fminf(SQ_TAIL_SLANT_MAX_M,along-sq_state.dx);
    }
    /* Leave stopping tolerance inside the original hard travel limit. */
    if (sq_state.return_bar) sq_state.tail_floor=sq_state.trip+sq_state.dx;
    sq_state.tail_floor=fminf(sq_state.tail_floor,sq_state.trip+sq_state.dx+.020f);
}

/* Only the confirmed RETURN exit can arm this last stretch. Keep the
 * endpoint in the vehicle frame via sq_predict, even on an empty image.
 * Bound total travel from this event, not from the latest missing frame. */
static void sq_arm_tail(uint32_t now_ms, float s, float e)
{
    if (sq_state.tail || !sq_state.crossed || sq_state.phase != SQ_LOCKED ||
        !sq_state.tracked || sq_state.lost_frames > 1U ||
        sq_state.dx <= 0.0f || sq_state.dx > SQ_TAIL_ARM_M ||
        s <= 0.0f || s > sq_state.length + .065f ||
        fabsf(sq_state.angle) > .70f || fabsf(sq_state.dy) > .068f ||
        fabsf(e) > .090f)
        return;
    sq_start_tail(now_ms);
}

/* One noisy visual update may disagree with a well-established, in-view
 * cap. Never waive a bad encoder prediction or add time/distance. The very
 * next observation must recover, and this allowance cannot be armed again. */
static uint8_t sq_tail_lateral_ok(uint8_t seen)
{
    float y = sq_state.dy, pred = sq_state.tail_pred_y;
    uint8_t visible = seen && !sq_state.lost_frames && sq_state.dx > .080f;
    if (sq_state.tail_review == 1U)
    {
        sq_state.tail_review = 2U;
        if (!visible || fabsf(pred) > .080f || fabsf(y) > .080f)
            return 0U;
    }
    if (fabsf(y) > .080f)
    {
        float jump = fabsf(y - pred);
        if (!visible || sq_state.return_bar || sq_state.tail_review || sq_state.tail_seen < 3U ||
            sq_state.tracked < 4U || fabsf(sq_state.angle) > .70f ||
            fabsf(pred) > .078f || fabsf(y) > .085f ||
            pred * y <= 0.0f || jump < .004f || jump > .012f)
            return 0U;
        sq_state.dy = pred;
        sq_state.tail_review = 1U;
    }
    if (!visible) sq_state.tail_seen = 0U;
    else if (sq_state.tail_seen < 3U) ++sq_state.tail_seen;
    return 1U;
}

/* Unwind the last right only with a measured cap. Keep tight pivots
 * (wheel ratio < .40); blend through release to |k| = 3.8, ratio .617
 * at 124.5 mm track. No jump back to a tighter turn as the car aligns. */
static float sq_release_right(float ax, float ay, uint8_t visible_tip)
{
    if (!visible_tip || ax < .110f || ay >= 0.0f || -ay > ax) return ay;
    float k = -2.0f * ay / (ax * ax + ay * ay);
    if (k >= 6.89f || k <= 3.80f) return ay;
    float released = 3.80f + (6.89f - 3.80f) * fmaxf(0.0f, k - 6.55f) / (6.89f - 6.55f);
    /* Invert pure pursuit on its shallow branch, keeping the same ax. */
    float t = ax * released;
    return -ax * t / (1.0f + sqrtf(fmaxf(0.0f, 1.0f - t * t)));
}

/* Use the extra steering range only on a measured end, never on the
 * odometry-only tail. Ramp from 18% at 30 mm to 30% at 60 mm. With
 * ax >= 123 mm this keeps |k| <= 4.48, below pivot entry on either side. */
static float sq_tail_aim(float ax, float dy, uint8_t visible_tip)
{
    float slope = .18f;
    if (visible_tip && fabsf(dy) > .030f)
        slope += fminf(.12f, 4.0f * (fabsf(dy) - .030f));
    return fminf(slope * ax, fmaxf(-slope * ax, dy));
}

/* Track the tangent through the crossing, then aim at the remaining cap.
 * Fade steering near the axle so a disappearing tip cannot cause a pivot. */
static void sq_drive_tip(line_follow_setpoint_t *next, uint8_t seen, uint32_t now_ms)
{
    const uint8_t visible_tip = seen && !sq_state.return_bar && sq_state.tracked >= 4U;
    if (seen && sq_state.dx > .1f)
        sq_refine_axis();
    seen=sq_check_return_distance(seen,now_ms);
    float co = cosf(sq_state.angle), si = sinf(sq_state.angle);
    float s = sq_state.dx * co + sq_state.dy * si;
    float e = co * sq_state.dy - si * sq_state.dx;
    next->diag.locked_exit = PURE_PURSUIT_EXIT_STRAIGHT;
    next->diag.exit_lost_frames = sq_state.lost_frames;
    sq_arm_tail(now_ms,s,e);
    if (sq_state.tail)
    {
        uint32_t dt = now_ms - sq_state.motion_ms;
        /* A late centimetre must not restart an expired motion timer. */
        if (dt <= 150U && sq_state.trip - sq_state.tail_trip >= .010f)
        {
            /* The observed capture-to-control delay is about 10 ms.
             * Soften only steering. Arrival still needs actual travel. */
            sq_state.tail_lead = dt ?
                fminf(.005f,(sq_state.trip - sq_state.tail_trip) * 10.0f / (float)dt) : 0.0f;
            sq_state.motion_ms = now_ms;
            sq_state.tail_trip = sq_state.trip;
        }
        if (now_ms - sq_state.tail_ms > SQ_TAIL_TIME_MS || dt > 150U)
            sq_state.tail_guard = SQ_LIMIT_TIME;
        else if (sq_state.tail_budget < 0.0f)
            sq_state.tail_guard = SQ_LIMIT_TRAVEL;
        else if (fabsf(sq_state.angle) > .95f || !sq_tail_lateral_ok(seen))
            sq_state.tail_guard = SQ_LIMIT_POSE;
        if (sq_state.tail_guard)
        {
            sq_stop(next, STOP_EXIT_LOST);
            return;
        }
        if (sq_state.tail_review == 1U)
        {
            s = sq_state.dx * co + sq_state.dy * si;
            e = co * sq_state.dy - si * sq_state.dx;
        }
        if (s <= 0.0f || sq_state.dx <= 0.0f)
        {
            uint8_t done = fabsf(e) <= .060f && s >= -.035f && sq_state.dx >= -.035f;
            /* A shifting cap can cross the axle plane too early. Finish
             * only the small, independently measured remainder, straight. */
            float left=sq_state.tail_floor-sq_state.trip;
            if (left > .030f) done = 0U;
            if (done && left > 0.0f)
            {
                sq_steer(next,SQ_EXIT_SPEED_MPS,SQ_EXIT_LOOKAHEAD_M,0.0f);
                return;
            }
            if (!done)
                sq_state.tail_guard = left > .030f || s < -.035f || sq_state.dx < -.035f ?
                    SQ_LIMIT_TRAVEL : SQ_LIMIT_POSE;
            sq_stop(next, done ? STOP_FINISH : STOP_EXIT_LOST);
            return;
        }
        float ax = fmaxf(SQ_EXIT_LOOKAHEAD_M,sq_state.dx);
        /* Keep the usual response if already converging. Do not amplify
         * an isolated observation or the single frame under review. */
        uint8_t correct = visible_tip && sq_state.tail_seen >= 2U &&
            sq_state.tail_review != 1U && sq_state.dy * sq_state.tail_prev_y > 0.0f &&
            fabsf(sq_state.dy) >= fabsf(sq_state.tail_prev_y) - .001f;
        float ay = sq_tail_aim(ax, sq_state.dy, correct);
        ay *= fminf(1.0f,fmaxf(0.0f,sq_state.dx-sq_state.tail_lead)/.060f);
        sq_steer(next,SQ_EXIT_SPEED_MPS,ax,ay);
        return;
    }
    /* A missed, misaligned approach is not the terminal blind area. */
    if (s <= 0.0f || sq_state.dx <= 0.0f ||
        (!seen && (now_ms - sq_state.last_seen_ms > 60U || sq_state.missing > .020f)))
    {
        sq_stop(next, STOP_EXIT_LOST);
        return;
    }
    float ax = SQ_EXIT_LOOKAHEAD_M * co - e * si;
    float ay = SQ_EXIT_LOOKAHEAD_M * si + e * co;
    ay = sq_release_right(ax, ay, visible_tip);
    float curvature = 2.0f * ay / (ax * ax + ay * ay);
    float v = fminf(SQ_EXIT_SPEED_MPS, fmaxf(.13f, 1.55f * s));
    if (fabsf(curvature) > 1.0f)
        v = fminf(v, 1.92f / fabsf(curvature));
    if (!seen) v = fminf(v, .16f);
    sq_steer(next, v, ax, ay);
}

static void sq_acquire(line_follow_setpoint_t *next, const sq_tip_t *tip,
                       uint8_t from_bar, uint32_t now_ms)
{
    if (!tip->support)
    {
        sq_state.confirm = 0U;
        if (sq_state.turn < -3.85f && next->command.target_omega > .45f &&
            (sq_state.trip > .8f || next->diag.junction_x_m > .05f))
            ++sq_state.mismatch;
        else if (sq_state.mismatch > 0U)
            --sq_state.mismatch;
        if (sq_state.mismatch >= 6U ||
            (sq_state.turn < -3.75f && sq_state.trip > 1.05f && next->command.target_omega >= 0.0f) ||
            sq_state.trip > 1.15f)
            sq_stop(next, STOP_EXIT_LOST);
        return;
    }
    float ex = tip->x - sq_state.dx, ey = tip->y - sq_state.dy;
    uint8_t consistent = sq_state.confirm && from_bar == sq_state.return_bar &&
                         ex * ex + ey * ey < .035f * .035f &&
                         fabsf(tip->angle - sq_state.angle) < .36f;
    sq_state.return_bar = from_bar;
    sq_state.dx = tip->x;
    sq_state.dy = tip->y;
    sq_state.angle = tip->angle;
    sq_state.length = tip->length;
    sq_state.confirm = 1U;
    if (consistent)
    {
        sq_state.phase = SQ_LOCKED;
        sq_state.tracked = from_bar ? 0U : 1U;
        sq_state.last_seen_ms = now_ms;
        if (from_bar)
        {
            sq_state.lost_frames = 1U;
            sq_start_tail(now_ms);
        }
    }
}

/* now_ms is a wrapping millisecond counter. Use unsigned differences. */
static void route_square_update(line_follow_setpoint_t *next, float ds_m, float dtheta_rad,
                                uint32_t now_ms)
{
    if (sq_state.phase == SQ_FINISHED || sq_state.phase == SQ_GUARD)
    {
        sq_stop(next, sq_state.stop_reason);
        return;
    }
    line_follow_stop_reason_t reason = next->diag.reason;
    if (reason == STOP_CAMERA_TIMEOUT || reason == STOP_CONTROL_TIMEOUT ||
        reason == STOP_CAMERA_NOT_READY || reason == STOP_INVALID_PARAM ||
        reason == STOP_IPM_FAILED)
    {
        sq_stop(next, reason);
        return;
    }
    if (!isfinite(ds_m) || !isfinite(dtheta_rad) || fabsf(ds_m) > .05f || fabsf(dtheta_rad) > .45f)
    {
        sq_stop(next, STOP_INVALID_PARAM);
        return;
    }
    if (sq_state.phase == SQ_APPROACH)
    {
        sq_enter(next, ds_m, dtheta_rad, now_ms);
        return;
    }

    sq_state.trip += ds_m;
    sq_state.turn += dtheta_rad;
    if (sq_state.phase == SQ_LOOP || sq_state.phase == SQ_SEARCH)
    {
        if (sq_state.trip > 1.38f || sq_state.turn > .8f || sq_state.turn < -6.85f)
        {
            sq_stop(next, STOP_ROUTE_MISMATCH);
            return;
        }
        if (route_square_entry_active())
        {
            sq_enter(next, ds_m, dtheta_rad, now_ms);
            return;
        }
        /* This gate opens the search only. Two spatially consistent caps
         * or two consistent return crossings must confirm the exit. */
        if (sq_state.phase == SQ_LOOP && sq_state.trip > .50f && sq_state.turn < -3.0f)
            sq_state.phase = SQ_SEARCH;
        if (!sq_last_right(next,now_ms)) sq_loop(next);
        if (sq_state.phase == SQ_LOOP)
            return;
    }

    if (sq_state.tail) sq_state.tail_prev_y = sq_state.dy;
    if (sq_state.confirm || sq_state.phase == SQ_LOCKED)
        sq_predict(ds_m, dtheta_rad);
    if (sq_state.tail)
    {
        sq_state.tail_budget -= fabsf(ds_m);
        /* This is the odometry-only prior. A stale or cropped observation
         * cannot qualify for a one-frame visual recheck. */
        if (now_ms - sq_state.last_seen_ms > 40U) sq_state.tail_seen = 0U;
        sq_state.tail_pred_y = !sq_state.lost_frames && sq_state.tail_seen &&
            sq_state.dx > .080f && fabsf(sq_state.angle) <= .95f ? sq_state.dy : 1.0f;
    }
    /* A few pixels at the bottom cannot move the finish line. */
    sq_tip_t tip = sq_state.tail && sq_state.dx <= .080f ? (sq_tip_t){0} : sq_find_tip();
    if (sq_state.phase == SQ_SEARCH)
    {
        uint8_t from_bar = !tip.support;
        if (from_bar) tip = sq_return_tip();
        sq_acquire(next, &tip, from_bar, now_ms);
        if (sq_state.phase != SQ_LOCKED)
            return;
        if (from_bar) tip.support = 0U;
    }
    else if (tip.support)
    {
        if (sq_state.tail && fabsf(tip.y) > .090f) sq_state.tail_pred_y = 1.0f;
        sq_state.dx = .4f * sq_state.dx + .6f * tip.x;
        sq_state.dy = .4f * sq_state.dy + .6f * tip.y;
        sq_state.lost_frames = 0U;
        sq_state.missing = 0.0f;
        if (sq_state.tracked < UINT16_MAX)
            ++sq_state.tracked;
        sq_state.last_seen_ms = now_ms;
    }
    else
    {
        sq_state.missing += fabsf(ds_m);
        ++sq_state.lost_frames;
    }
    sq_drive_tip(next, tip.support, now_ms);
}

#endif /* ROUTE_SQUARE_H_INCLUDED */
