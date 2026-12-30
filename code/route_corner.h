#ifndef ROUTE_CORNER_H_INCLUDED
#define ROUTE_CORNER_H_INCLUDED

/* Last L bend between hexagon exit and square entry. Private to the camera
 * task. Include after route_square.h. No whole-course nearest-point search. */
#include <math.h>

typedef struct {
    uint8_t phase, hits, misses, confirmed, aligned, turning, have_arm;
    float cx, cy, yaw, trip, turn_trip, initial_heading;
    float bend, bar, missed_m, lane_slope, lane_offset, entry_x;
    uint32_t seen_ms;
    pure_pursuit_command_t previous;
} route_corner_state_t;

static route_corner_state_t corner_state;

/* Defined by the exit tracker, which owns the approach before handoff. */
static uint8_t rc_exit_axis(float *slope, float *offset);

static void route_corner_reset(void)
{
    corner_state = (route_corner_state_t){0};
    corner_state.hits = rc_exit_axis(&corner_state.lane_slope,&corner_state.lane_offset);
}

static uint8_t rc_stop(line_follow_setpoint_t *next, line_follow_stop_reason_t reason)
{
    next->status = PURE_PURSUIT_STOP;
    next->diag.status = PURE_PURSUIT_STOP;
    next->command = (pure_pursuit_command_t){0};
    next->diag.reason = reason;
    next->diag.locked_exit = 0U;
    return 2U;
}

/* Look for the farthest thin strip in each left-side column. This ignores
 * the nearer return from the hexagon and reflections to the right of the
 * incoming tape. Width is measured in the ground plane. */
static int rc_left_points(ipm_ground_point_t *pts)
{
    int n = 0;
    for (int u = 3; u <= 93; u += 5)
    {
        for (int r = 1; r < (int)MT9V03X_1_H;)
        {
            if (frame_copy[r][u] <= LINE_WHITE_THRESHOLD) { ++r; continue; }
            int start = r;
            while (r < (int)MT9V03X_1_H && frame_copy[r][u] > LINE_WHITE_THRESHOLD)
                ++r;
            if (start == 1 || r == (int)MT9V03X_1_H || r - start < 2) continue;
            ipm_ground_point_t p, q;
            if (ipm_uv_to_ground((float)u, (float)start, &p) != IPM_OK ||
                ipm_uv_to_ground((float)u, (float)(r - 1), &q) != IPM_OK)
                continue;
            if (p.x - q.x < .005f || p.x - q.x > .065f) continue;
            float x = .5f*(p.x + q.x), y = .5f*(p.y + q.y);
            if (x < .065f || x > .53f || y < .008f || y > .40f) continue;
            pts[n++] = (ipm_ground_point_t){x,y};
            break;
        }
    }
    return n;
}

/* Require a long coherent arm. A specular patch alone cannot qualify. */
static int rc_left_fit(float *k, float *c, float *near_y, float *far_y)
{
    ipm_ground_point_t p[19];
    int n = rc_left_points(p), votes = 0;
    float slope = 0, offset = 0, best = 0;
    for (int i = 0; i < n; ++i)
    {
        for (int j = i + 1; j < n; ++j)
        {
            float dy = p[i].y - p[j].y;
            if (dy < .090f) continue;
            float a = (p[i].x - p[j].x)/dy, b = p[i].x - a*p[i].y;
            if (a < -.85f || a > (corner_state.phase ? 1.85f : .85f)) continue;
            if (b < -.08f || b > .51f) continue;
            int support = 0;
            float cost = 0;
            for (int l = 0; l < n; ++l)
            {
                float d = fabsf(p[l].x - a*p[l].y - b);
                if (d < .014f) { ++support; cost += d; }
            }
            float score = support - cost*9.0f;
            if (score > best)
            {
                slope = a;
                offset = b;
                votes = support;
                best = score;
            }
        }
    }
    if (votes < 6) return 0;
    float sx = 0, sy = 0, syy = 0, sxy = 0;
    *near_y = 1.0f;
    *far_y = 0;
    for (int i = 0; i < n; ++i)
    {
        float x = p[i].x, y = p[i].y;
        if (fabsf(x - slope*y - offset) >= .014f) continue;
        sx += x; sy += y; syy += y*y; sxy += x*y;
        if (y < *near_y) *near_y = y;
        if (y > *far_y) *far_y = y;
    }
    float det = votes*syy - sy*sy;
    if (det < .004f) return 0;
    *k = (votes*sxy - sx*sy)/det;
    *c = (sx - *k*sy)/votes;
    return votes;
}

/* Agreement between two independent IPM fits is required to acquire the L.
 * The short spur at the hex exit cannot pass the forward-gap test. */
static int rc_corner(float m, float b, float k, float c, float far_y,
                     float *cx, float *cy)
{
    if (fabsf(k + m) > .48f || 1.0f - k*m < .55f) return 0;
    float x = (c + k*b)/(1.0f - k*m), y = m*x + b;
    if (x < .120f || x > .440f || fabsf(y) > .18f || far_y - y < .095f) return 0;
    int left = 0, incoming = 0, ahead = 0;
    for (int i = 1; i <= 6; ++i)
    {
        float d = .020f*i;
        left += sq_pixel(x + k*d, y + d) == 1;
        incoming += sq_pixel(x - d, y - m*d) == 1;
        ahead += sq_pixel(x + d, y + m*d) == 1;
    }
    if (left < 4 || incoming < 3 || ahead > 3) return 0;
    *cx = x;
    *cy = y;
    return 1;
}

static void rc_command(line_follow_setpoint_t *next, float ax, float ay, uint32_t ms)
{
    sq_steer(next, .23f, ax, ay);
    if (corner_state.phase == 1U)
        next->diag.locked_exit = PURE_PURSUIT_EXIT_LEFT;
    corner_state.misses = 0U;
    corner_state.missed_m = 0.0f;
    corner_state.previous = next->command;
    corner_state.seen_ms = ms;
}

/* An incomplete fit may keep its last curvature only when several
 * cross-sections still see tape near the same branch. */
static int rc_partial_tape(void)
{
    route_corner_state_t *s = &corner_state;
    uint8_t left = s->phase == 1U && s->have_arm;
    float co = left ? cosf(s->bend) : 1.0f;
    float si = left ? sinf(s->bend) : 0.0f;
    float slope = s->previous.aim_y / fmaxf(.065f, s->previous.aim_x);
    int support = 0;
    for (int i = 0; i < 10; ++i)
    {
        float t = (left ? .025f : .075f) + .017f*i;
        float x = left ? s->bar*co + t*si : t;
        float y = left ? t*co - s->bar*si : t*slope;
        int hits = 0;
        for (int j = -7; j <= 7; ++j)
        {
            float d = .006f*j;
            hits += sq_pixel(x + (left ? d*co : 0), y + (left ? -d*si : d)) == 1;
        }
        if (hits >= 2 && hits <= 10 && ++support >= 3) return 1;
    }
    return 0;
}

static uint8_t rc_missing(line_follow_setpoint_t *next, uint32_t ms)
{
    route_corner_state_t *s = &corner_state;
    s->hits = 0U;
    s->entry_x = 0.0f;
    if (!s->misses && !s->previous.target_vel) s->seen_ms = ms;
    ++s->misses;
    if (ms - s->seen_ms > 120U || s->missed_m > .040f || !rc_partial_tape())
        return rc_stop(next, STOP_NO_LINE);
    if (!s->previous.target_vel || (s->phase == 1U && s->previous.target_omega <= 0.0f))
    {
        /* Never invent a direction on a partially occluded first frame. */
        rc_stop(next, STOP_NO_LINE);
        return 0U;
    }
    next->command = corner_state.previous;
    next->status = PURE_PURSUIT_JUNCTION;
    next->diag.status = PURE_PURSUIT_JUNCTION;
    next->diag.locked_exit = corner_state.phase == 1U ?
        PURE_PURSUIT_EXIT_LEFT : PURE_PURSUIT_EXIT_STRAIGHT;
    next->diag.reason = STOP_NONE;
    return 0U;
}

/* Return 0 while controlling the approach or bend, 1 on the last confirmed
 * outgoing-lane frame, 2 for a latched stop. The caller checks camera age
 * before invoking this function and latches every stop request. */
static uint8_t route_corner_update(line_follow_setpoint_t *next, float ds,
                                   float da, uint32_t ms)
{
    route_corner_state_t *s = &corner_state;
    line_follow_stop_reason_t reason = next->diag.reason;
    if (reason == STOP_CAMERA_TIMEOUT || reason == STOP_CONTROL_TIMEOUT ||
        reason == STOP_CAMERA_NOT_READY || reason == STOP_INVALID_PARAM ||
        reason == STOP_IPM_FAILED)
        return rc_stop(next, reason);
    if (!isfinite(ds) || !isfinite(da) || fabsf(ds) > .05f || fabsf(da) > .45f)
        return rc_stop(next, STOP_INVALID_PARAM);
    s->trip += fabsf(ds);
    s->missed_m += fabsf(ds);
    if (s->trip > 1.12f) return rc_stop(next, STOP_ROUTE_MISMATCH);
    if (s->phase)
    {
        s->yaw += da;
        s->turn_trip += fabsf(ds);
        if (s->phase == 1U && s->have_arm)
        {
            s->bar -= ds*cosf(s->bend + .5f*da);
            s->bend += da;
        }
        /* Allow one short confirmation window only on the outgoing lane.
         * A missing or inconsistent crossing still stops at the old limit. */
        if (s->yaw < -.85f || s->yaw > 2.65f || s->turn_trip > .78f ||
            (s->turn_trip > .72f && s->phase != 2U))
            return rc_stop(next, STOP_ROUTE_MISMATCH);
    }

    float m = 0, b = 0, far_x = 0;
    /* The same tape rotates from a horizontal to a longitudinal strip.
     * A displaced car may still see the entire strip at a large offset.
     * Widen only for a previously observed turning arm. Do not use this
     * wider search to acquire a new corner or choose a square exit. */
    uint8_t turning_lane = s->phase == 2U ||
                          (s->phase == 1U && s->have_arm && s->turn_trip > .14f &&
                           (s->turning || s->bend > .54f));
    uint8_t have = 0U;
    if (s->phase == 2U)
    {
        float co=cosf(da), si=sinf(da);
        float den=co+s->lane_slope*si;
        if (den > .6f)
        {
            m=(s->lane_slope*co-si)/den;
            b=(s->lane_offset+s->lane_slope*ds)/den;
            have=1U;
        }
    }
    int lane = sq_fit_lane_limit(&m,&b,&far_x,have,turning_lane ? .15f : .085f);
    uint8_t strong = lane >= 9 && far_x >= .235f && fabsf(b) < .15f &&
                     fabsf(m*.170f+b) < .115f && sq_pixel(.170f,m*.170f+b)==1;
    if (fabsf(b) > .085f && !strong) lane=0;
    /* Just after the fork, a diagonal near the centre can steal several
     * rows from the locked straight. Follow a displaced axis only when it
     * is supported at both preview distances in the CURRENT image. */
    if (!s->phase && s->hits && (s->trip < .20f || fabsf(s->lane_offset) > .065f))
    {
        float co=cosf(da), si=sinf(da);
        float den=co+s->lane_slope*si;
        if (den>.65f)
        {
            float a=(s->lane_slope*co-si)/den;
            float off=(s->lane_offset+s->lane_slope*ds)/den;
            float pred=.17f*a+off, far=0.0f;
            int n=sq_fit_lane_limit(&a,&off,&far,1U,.120f);
            float at=.17f*a+off;
            if (n>=9 && far>=.235f && fabsf(at)<.115f &&
                fabsf(at-pred)<.040f && sq_pixel(.17f,at)==1 &&
                sq_pixel(.23f,.23f*a+off)==1)
            {
                m=a;
                b=off;
                lane=n;
                far_x=far;
            }
        }
    }
    /* Skid steering can move the wheel prediction outside the visual
     * search window. Retry once along the last *observed* axis, never
     * accepting an unrelated strip or extrapolating across a blank frame. */
    if (s->phase == 2U && have && (!lane || far_x < .145f) &&
        ms - s->seen_ms <= 100U && s->previous.aim_x > .14f)
    {
        float a = s->lane_slope, c = s->lane_offset, far = 0.0f;
        int n = sq_fit_lane_limit(&a,&c,&far,1U,.15f);
        float at = .170f*a+c;
        if (n >= 9 && far >= .235f && fabsf(c) < .15f && fabsf(at) < .115f &&
            fabsf(at-s->previous.aim_y) < .040f && sq_pixel(.17f,at) == 1)
        {
            lane = n;
            m = a;
            b = c;
            far_x = far;
            strong = 1U;
        }
    }
    float k = 0, c = 0, near_y = 0, far_y = 0;
    int arm = s->phase >= 2U ? 0 : rc_left_fit(&k, &c, &near_y, &far_y);
    if (!s->phase)
    {
        float x, y;
        if (lane && arm && rc_corner(m,b,k,c,far_y,&x,&y))
        {
            uint8_t same = s->confirmed && fabsf(x - (s->cx - ds)) < .042f &&
                           fabsf(y - s->cy) < .060f + .30f*fabsf(da);
            s->confirmed = same ? 2U : 1U;
            s->cx = x;
            s->cy = y;
            if (same && x < .305f && (x < .215f || fabsf(.165f*m+b)<.060f))
            {
                s->phase = 1U;
                s->initial_heading = atan2f(1.0f, k);
            }
        }
        else s->confirmed = 0U;
        if (!s->phase)
        {
            if (!lane || far_x < .135f) return rc_missing(next, ms);
            s->hits = (uint8_t)lane;
            s->lane_slope = m;
            s->lane_offset = b;
            float ax = fminf(.165f, far_x);
            rc_command(next, ax, m*ax + b, ms);
            return 0U;
        }
    }

    /* As the car turns the left arm rotates into the forward field. It must
     * pass through an oblique observation before a longitudinal fit can
     * take control. A straight approach alone can never cause handover. */
    if (s->phase == 1U)
    {
        if (arm && k > .64f && (c < .13f ||
            (s->have_arm && s->turn_trip > .14f && s->bend > .44f))) s->turning = 1U;
        if (lane && m > .40f && far_x > .18f && s->turn_trip > .155f && s->yaw > .26f)
            s->turning = 1U;
        uint8_t still_ahead = arm && k < .95f && c > .055f && c < .34f;
        uint8_t same_arm = s->have_arm && fabsf(atan2f(1.0f,m) - s->bend) < .60f;
        /* In the two parameterizations, the normal distance is bar
         * and -b/sqrt(1+m^2). Require that they describe the same tape. */
        uint8_t linked = strong && fabsf(s->bar + b/sqrtf(1.0f+m*m)) < .065f &&
                         s->initial_heading-atanf(m) > .85f;
        if (!still_ahead && same_arm && s->turning && lane && far_x > .185f &&
            (s->yaw > .35f || (linked && s->yaw > .16f)) &&
            s->turn_trip > .17f && (fabsf(b) < .075f || linked) && m > -.22f)
            s->phase = 2U;
    }
    if (s->phase == 1U)
    {
        if (!arm || c < -.04f || c > .36f) return rc_missing(next,ms);
        s->hits = (uint8_t)arm;
        /* Closest point on x=k*y+c plus a preview along its positive-y
         * tangent. Shorten preview on the first approach to the corner. */
        float co = 1.0f/sqrtf(1.0f + k*k);
        float d = c*co;
        float angle = atanf(k);
        if (s->have_arm && (fabsf(d - s->bar) > .074f || fabsf(angle - s->bend) > .48f))
            return rc_missing(next,ms);
        s->have_arm = 1U;
        s->bar = d;
        s->bend = angle;
        float look = fminf(.155f, fmaxf(.037f, .302f - d));
        float ay = fmaxf(.028f, fmaxf(near_y, fminf(far_y, (look - k*d)*co)));
        float ax = c + k*ay;
        if (ax < .045f) return rc_missing(next,ms);
        rc_command(next,ax,ay,ms);
        return 0U;
    }
    /* At this point the original left arm has already rotated into the
     * longitudinal fit. A crossbar on BOTH sides of that same lane is a
     * direct landmark, even if the wheel-integrated yaw is still small. */
    float entry = 0.0f;
    float rotation = s->initial_heading - atanf(m);
    if (strong && s->turn_trip > .24f && rotation > .90f &&
        fabsf(m) < .42f && fabsf(b) < .070f && fabsf(.17f*m+b) < .075f)
    {
        float x_bar = sq_crossbar(m,b,far_x);
        if (x_bar > .105f) entry = x_bar;
    }
    uint8_t paired = entry > 0.0f && s->entry_x > 0.0f &&
                     ms - s->seen_ms <= 75U &&
                     fabsf(entry - (s->entry_x - ds)) < .035f;
    if (s->turn_trip > .72f && (entry <= 0.0f || (s->entry_x > 0.0f && !paired)))
        return rc_stop(next, STOP_ROUTE_MISMATCH);
    s->entry_x = entry;
    if (!lane || far_x < .145f)
    {
        s->aligned = 0U;
        return rc_missing(next,ms);
    }
    s->hits = (uint8_t)lane;
    s->lane_slope = m;
    s->lane_offset = b;
    float x = fminf(.170f,far_x);
    rc_command(next,x,m*x+b,ms);
    if (paired)
    {
        s->phase = 3U;
        return 1U;
    }
    /* Without a confirmed landmark, retain the odometry and alignment gate. */
    if (s->yaw > .60f && s->turn_trip > .29f && rotation > .90f &&
        fabsf(m) < .31f && fabsf(b) < .043f && far_x > .245f && lane >= 9)
    {
        if (++s->aligned >= 3U)
        {
            s->phase = 3U;
            return 1U;
        }
    }
    else s->aligned = 0U;
    return 0U;
}

#endif /* ROUTE_CORNER_H_INCLUDED */
