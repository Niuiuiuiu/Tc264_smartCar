#ifndef ROUTE_MEMORY_H_INCLUDED
#define ROUTE_MEMORY_H_INCLUDED

/* Private to line_follow_task.c. The control ISR validates wheel counts.
 * Pose, route order and exit locks belong exclusively to the camera task. */
#include <math.h>
#include "car_cfg.h"
#include "route_model.h"
#include "route_square.h"
#include "route_corner.h"
#include "route_hex.h"
#include "route_filter.h"

enum {
    RM_TRACK = 1, RM_HEX_IN, RM_HEX_LOOP, RM_HEX_OUT,
    RM_SQUARE_IN, RM_SQUARE_LOOP, RM_SEEK, RM_LOCK, RM_FINISH, RM_GUARD
};
enum { RM_ODOM = 1, RM_EXIT = 2, RM_PREDICT = 4, RM_VISION = 8, RM_LINE = 16, RM_BAR = 32 };
#define RM_COUNT_M (3.14159265f * CAR_WHEEL_DIAMETER_M / CAR_ENCODER_COUNTS_PER_WHEEL_REV)

static volatile int32_t rm_left, rm_right;
static volatile uint8_t rm_invalid;
static uint8_t rm_encoder_cooldown;  /* Only the control ISR decrements this. */
static struct {
    float x, y, theta, s, ds, da, missed, anchor;
    uint8_t anchor_leg, hold_line;
    float unmatched;
    ipm_ground_point_t last_aim;
    uint32_t tick, ms, state_ms, seen_ms, last_drive_ms;
    uint8_t state, visit, hits, flags, started, valid, seen;
    line_follow_stop_reason_t reason;
} rm;

static float rm_limit(float v, float limit)
{
    return fmaxf(-limit, fminf(limit, v));
}

static void route_control_sample(const line_follow_diagnostics_t *d, uint32_t elapsed)
{
    if (!d->frame_id) return;
    if (!elapsed || elapsed >= timeout_ticks ||
        !isfinite(d->left_speed) || !isfinite(d->right_speed) ||
        rm_left > 30000 || rm_left < -30000 || rm_right > 30000 || rm_right < -30000)
    {
        rm_invalid = 1U;
        return;
    }
    /* Discard one isolated reverse impulse on a positively driven wheel
     * with a current visual target. Repeated, bilateral and timing faults
     * still invalidate the current interval and latch the route guard. */
    if (fabsf(d->left_speed) > CAR_ENCODER_STEP_LIMIT ||
        fabsf(d->right_speed) > CAR_ENCODER_STEP_LIMIT)
    {
        /* Blank both PWM outputs for this sample. chassis_stop() would
         * clear the hardware counters a second time. Preserve raw TC01. */
        drv_motor_set_duty(&motor_left.info,0U);
        drv_motor_set_duty(&motor_right.info,0U);
        float dt = (float)elapsed*tick_seconds;
        int left = d->left_speed < -CAR_ENCODER_STEP_LIMIT;
        float spike = left ? d->left_speed : d->right_speed;
        float other = left ? d->right_speed : d->left_speed;
        float target = left ? d->left_target : d->right_target;
        if (!rm_invalid && !rm_encoder_cooldown && d->route_state == RM_TRACK &&
            (d->route_flags & RM_VISION) && d->status == PURE_PURSUIT_TRACK &&
            d->reason == STOP_NONE && !d->exit_mask && !d->locked_exit &&
            dt >= .008f && dt <= .012f && target > 0.0f &&
            spike < -CAR_ENCODER_STEP_LIMIT && spike >= -900.0f &&
            fabsf(other) <= 350.0f)
            rm_encoder_cooldown = 10U;
        else
            rm_invalid = 1U;
        return;
    }
    if (rm_encoder_cooldown) --rm_encoder_cooldown;
    rm_left += (int32_t)d->left_speed;
    rm_right += (int32_t)d->right_speed;
}

static void rm_set(uint8_t state)
{
    if (rm.state != state)
    {
        rm.state = state;
        rm.state_ms = rm.ms;
    }
}

static void rm_start(unsigned leg, float along)
{
    const route_vertex_t *v = &route_map[leg];
    rm.x = v->x + along*v->tx;
    rm.y = v->y + along*v->ty;
    rm.theta = atan2f(v->ty, v->tx);
    rm.s = v->s + along;
    rm.visit = (uint8_t)leg;
    rm_set(leg == 40U ? RM_SQUARE_IN : leg >= 32U ? RM_HEX_IN : RM_TRACK);
}

static void route_reset(void)
{
    rm_left = rm_right = 0;
    rm_invalid = 0U;
    rm_encoder_cooldown = 0U;
    memset(&rm, 0, sizeof(rm));
    rm_start(CAR_ROUTE_START_VISIT, 0.0f);
    route_hex_reset();
    route_corner_reset();
    route_square_reset();
}

#ifdef ROUTE_TESTING
/* PC tests can start part way through. The car always starts at visit 0. */
static void route_test_start(unsigned visit)
{
    if (visit == 3U) rm_start(3U, 0);
    else if (visit == 31U || visit == 32U || visit == 33U || visit == 41U)
        rm_start(visit-1U, route_map[visit].s - route_map[visit-1U].s -
                 (visit == 31U ? .17f : .36f));
}
#endif

static uint8_t route_entry_locked(void)
{
    return (rm.state == RM_SQUARE_IN || rm.state == RM_SQUARE_LOOP) &&
           route_square_entry_active();
}

static uint8_t route_owns_target(void)
{
    return rm.state < RM_SQUARE_IN || rm.state >= RM_SEEK || route_entry_locked();
}

static void route_begin_frame(uint32_t tick)
{
    uint32_t saved = interrupt_global_disable();
    int32_t left = rm_left, right = rm_right;
    uint8_t bad = rm_invalid;
    rm_left = rm_right = 0;
    rm_invalid = 0U;
    interrupt_global_enable(saved);

    if (rm.started && tick-rm.tick >= timeout_ticks && rm.state < RM_FINISH)
    {
        rm_set(RM_GUARD);
        rm.reason = STOP_CAMERA_TIMEOUT;
    }
    if (rm.started)
        rm.ms += (uint32_t)((float)(tick-rm.tick) * (1000.0f*tick_seconds) + .5f);
    rm.started = 1U;
    rm.tick = tick;
    rm.ds = .5f * (float)(left+right) * RM_COUNT_M;
    rm.da = (float)(right-left) * RM_COUNT_M / CAR_EFFECTIVE_TRACK_WIDTH_M;
    rm.valid = !bad && fabsf(rm.ds) <= .05f && fabsf(rm.da) <= .45f;
    rm.flags = rm.valid ? RM_ODOM : 0U;
    rm.hits = 0U;
    if (rm.state >= RM_SQUARE_IN && rm.state < RM_FINISH)
        route_filter_frame(route_square_phase());
}

static void rm_stop(line_follow_setpoint_t *next, line_follow_stop_reason_t reason)
{
    rm_set(reason == STOP_FINISH ? RM_FINISH : RM_GUARD);
    rm.reason = reason;
    next->status = PURE_PURSUIT_STOP;
    next->command = (pure_pursuit_command_t){0};
    next->diag.reason = reason;
}

/* A local point-to-line fit. Sample perpendicular to the planned tape,
 * rejecting wide junctions, cut-off runs and isolated reflections. */
static int rm_strip(float x, float y, float nx, float ny, float *offset)
{
    int first = -20, previous = -1, found = 0;
    float err = .080f;
    for (int k = -14; k <= 14; ++k)
    {
        int white = sq_pixel(x + k*.005f*nx, y + k*.005f*ny);
        if (white == 1 && previous == 0) first = k;
        if (white == 0 && previous == 1 && first != -20)
        {
            int n = k-first;
            float mid = (first+k-1)*.0025f;
            if (n >= 2 && n <= 9 && fabsf(mid) < err)
            {
                err = fabsf(mid);
                *offset = mid;
                found = 1;
            }
            first = -20;
        }
        if (white < 0) first = -20;
        previous = white;
    }
    return found;
}

/* Re-anchor the end of a long straight using its actual outgoing white strip.
 * Counts can be off by several cm over two metres. Only the expected next
 * bend is considered, with two independent frames and a bounded correction. */
static void rm_anchor(float co, float si)
{
    unsigned l = rm.visit;
    if (l != 3U && l != 31U && l != 32U && l != 39U) return;
    const route_vertex_t *v = &route_map[l], *out = v+1;
    float dx = out->x-rm.x, dy = out->y-rm.y;
    float before = dx*v->tx+dy*v->ty;
    if (before > (l == 3U ? .86f : .65f) || before < .068f) return;
    float tx = v->tx*co+v->ty*si, ty = v->ty*co-v->tx*si;
    float ux = out->tx*co+out->ty*si, uy = out->ty*co-out->tx*si;
    if (tx < .82f) return;
    float px = dx*co+dy*si-before*tx, py = dy*co-dx*si-before*ty;
    float best = 0.0f, score = -100.0f;
    for (int k=10; k<=42; k+=1)
    {
        float t = .01f*k;
        if (fabsf(before-t) > (l == 3U ? .5f : .28f)) continue;
        float x = px+t*tx, y = py+t*ty;
        if (sq_pixel(x,y)!=1 && sq_pixel(x-.01f*tx,y-.01f*ty)!=1) continue;
        int support=0;
        for (int j=2; j<=8; ++j)
        {
            float b=.019f*j;
            if (sq_pixel(x+b*ux,y+b*uy)==1) ++support;
        }
        if (support < 5) continue;
        int incoming=0;
        for (int j=1; j<=4; ++j)
        {
            float b=.018f*j;
            if (sq_pixel(x-b*tx,y-b*ty)==1) ++incoming;
        }
        if (incoming<2) continue;
        float q=(float)support+.5f*incoming-1.8f*fabsf(before-t);
        if (q > score) {score=q; best=t;}
    }
    if (best > 0)
    {
        if (rm.anchor_leg == l && fabsf(best-rm.anchor) < .035f)
        {
            float correction = rm_limit(.72f*(before-best),.036f);
            rm.x += correction*v->tx;
            rm.y += correction*v->ty;
        }
        rm.anchor = best;
        rm.anchor_leg = (uint8_t)l;
    }
    else
    {
        rm.anchor_leg = 0U;
        /* Continuous tape straight ahead rules out an early 90-degree turn. */
        if (l != 32U && before < .31f && before > .12f)
        {
            int straight = 0;
            for (int j=1; j<=6; ++j)
            {
                float b=before+.020f*j;
                straight += sq_pixel(px+b*tx,py+b*ty)==1;
            }
            if (straight>=5)
            {
                rm.x -= .014f*v->tx;
                rm.y -= .014f*v->ty;
            }
        }
    }
}

/* Never look for the closest point on the whole course. Visits 33 and 39
 * share a coordinate, but their outgoing tangents lead to different exits. */
static void rm_locate(void)
{
    float heading = rm.theta + .5f*rm.da;
    rm.x += rm.ds*cosf(heading);
    rm.y += rm.ds*sinf(heading);
    rm.theta += rm.da;
    float co = cosf(rm.theta), si = sinf(rm.theta);
    rm_anchor(co,si);
    float a=.25f,b=0,c=0,d=.25f,e=0,f=.032f,h=0,i=0,j=0;
    unsigned leg = rm.visit;
    const route_vertex_t *base = &route_map[rm.visit];
    float s0 = fmaxf(base->s,base->s+(rm.x-base->x)*base->tx+(rm.y-base->y)*base->ty);
    for (int k=0; k<16; ++k)
    {
        float s = s0 + .080f + .022f*k;
        while (leg < 40U && s > route_map[leg+1].s) ++leg;
        const route_vertex_t *v = &route_map[leg];
        float t = s-v->s;
        if (t < .013f || route_map[leg+1].s-s < .013f) continue;
        float dx = v->x + t*v->tx - rm.x, dy = v->y + t*v->ty - rm.y;
        float x = dx*co + dy*si, y = dy*co - dx*si;
        float nx = -v->ty, ny = v->tx, z = ny*dx - nx*dy;
        float offset = 0;
        if (x < .055f || !rm_strip(x,y,nx*co+ny*si,ny*co-nx*si,&offset)) continue;
        float w = .018f/fmaxf(.018f,fabsf(offset));
        a += w*nx*nx; b += w*nx*ny; c += w*nx*z;
        d += w*ny*ny; e += w*ny*z; f += w*z*z;
        h -= w*nx*offset; i -= w*ny*offset; j -= w*z*offset;
        ++rm.hits;
    }
    if (rm.hits >= 3U)
    {
        /* Damped symmetric 3x3 solve. On straights only the two observable
         * directions are corrected. Encoders carry the longitudinal term. */
        float D = d-b*b/a, E = e-b*c/a, I = i-b*h/a;
        float da = (j-c*h/a-E*I/D)/(f-c*c/a-E*E/D);
        float dy = (I-E*da)/D, dx = (h-b*dy-c*da)/a;
        rm.x += rm_limit(.65f*dx, .017f);
        rm.y += rm_limit(.65f*dy, .017f);
        rm.theta += rm_limit(.58f*da, .064f);
    }

    float nearest = 1e5f, best = rm.s;
    for (unsigned l=rm.visit; l<=rm.visit+1U && l<=40U; ++l)
    {
        const route_vertex_t *v = &route_map[l];
        float dx=rm.x-v->x, dy=rm.y-v->y;
        float t=fmaxf(0.0f,fminf(route_map[l+1].s-v->s,dx*v->tx+dy*v->ty));
        dx -= t*v->tx;
        dy -= t*v->ty;
        float dist = dx*dx+dy*dy;
        if (dist < nearest)
        {
            nearest = dist;
            best = v->s + t;
        }
    }
    /* A corner can cut across a vertex. With a poor fit, advance by
     * encoders instead of snapping to a nearby parallel step. A renewed
     * match may correct a corner but cannot jump multiple steps. */
    if (rm.visit >= 3U && rm.visit <= 31U)
    {
        if (rm.hits < 3U && rm.hold_line)
            best = rm.s + fmaxf(rm.ds,0.0f);
        else if (rm.hold_line || rm.unmatched > 0.0f)
            best = fminf(best,rm.s + fmaxf(rm.ds,0.0f) + .020f);
    }
    rm.s = fmaxf(rm.s, best);
    if (rm.visit<40U && rm.s >= route_map[rm.visit+1U].s-.0001f) ++rm.visit;
}

/* Follow the directed polyline to the first lookahead-circle intersection.
 * A short lookahead follows tight bends and avoids cutting across the steps. */
static uint8_t rm_drive(line_follow_setpoint_t *next)
{
    uint8_t locked = rm.state == RM_HEX_IN;
    float radius = .155f;
    float speed = rm.state == RM_TRACK ? .30f : .25f;
    if (rm.visit >= 17U && rm.visit <= 24U) speed = .245f;
    float co = cosf(rm.theta), si = sinf(rm.theta);
    uint8_t found = 0U;
    uint8_t local_zone = rm.visit >= 11U && rm.visit <= 30U;
    float dx = 0.0f, dy = 0.0f;
    for (unsigned l=rm.visit; l<=40U && l<=rm.visit+3U; ++l)
    {
        const route_vertex_t *v = &route_map[l];
        dx = v->x-rm.x;
        dy = v->y-rm.y;
        float along = dx*v->tx + dy*v->ty;
        float cross = dx*v->ty - dy*v->tx;
        float t = sqrtf(fmaxf(0.0f,radius*radius-cross*cross))-along;
        if (t < 0.0f || t > route_map[l+1].s-v->s) continue;
        if (local_zone && fabsf(cross) > radius) continue;
        found = 1U;
        dx += t*v->tx;
        dy += t*v->ty;
        break;
    }
    float x = dx*co+dy*si, y = dy*co-dx*si;
    if ((!found && local_zone) || !(x > .018f && x*x+y*y < .29f*.29f)) return 0U;
    if (rm.flags & RM_PREDICT) speed = .16f;
    next->command = route_aim(speed,x,y);
    next->status = locked ? PURE_PURSUIT_JUNCTION : PURE_PURSUIT_TRACK;
    next->diag.locked_exit = locked ? PURE_PURSUIT_EXIT_LEFT : 0U;
    if (locked) rm.flags |= RM_EXIT;
    next->diag.reason = STOP_NONE;
    return 1U;
}

/* Cruise only on a measured straight. The planned next bend can reduce
 * the clearance, but the map alone can never enable full speed. Distances
 * below use the entire observed trace, without changing the steering aim. */
static float rm_line_speed(const line_follow_setpoint_t *next, size_t n, size_t used)
{
    if (rm.hits < 3U) return .225f;
    if (rm.visit >= 17U && rm.visit <= 24U) return .245f;
    const float normal = .30f;
    if (rm.state != RM_TRACK || rm.visit >= 32U || rm.hits < 5U ||
        next->diag.exit_mask || next->diag.junction_x_m > 0.0f || n < 12U)
        return normal;

    float clear = route_map[rm.visit+1U].s - rm.s;
    /* 250 -> 120 at 14 counts/10 ms takes about 6 cm at the
     * commanded wheel speeds. Leave another 20 cm for corner entry. */
    const float slow_m = .20f, full_m = .46f;
    /* Do not give a burst of throttle between successive short corners. */
    if (clear <= slow_m || route_map[rm.visit+1U].s - route_map[rm.visit].s < full_m)
        return normal;
    ipm_ground_point_t first = ground_path[0], near_pt = ground_path[used-1U];
    float span = near_pt.x - first.x;
    if (near_pt.x < .185f || span < .08f) return normal;
    float slope = (near_pt.y-first.y)/span;
    float lateral = fabsf(first.y + slope*(.16f-first.x));
    if (fabsf(slope) >= .42f || lateral >= .055f) return normal;

    float last_x = first.x;
    for (size_t i=1U; i<n; ++i)
    {
        ipm_ground_point_t p = ground_path[i];
        if (p.x <= last_x || p.x-last_x > .060f ||
            fabsf(p.y-first.y-slope*(p.x-first.x)) > .014f) break;
        last_x = p.x;
        if (last_x >= full_m) break;
    }
    /* Linear speed squared vs distance gives constant deceleration.
     * A large heading or lateral error can only lower this ceiling. */
    clear = fminf(clear,last_x);
    if (clear <= slow_m) return normal;
    float gain = fminf(1.0f,(clear-slow_m)/(full_m-slow_m));
    float align = fminf(1.0f,(.42f-fabsf(slope))/.20f);
    align = fminf(align,(.055f-lateral)/.022f);
    const float cruise = CAR_DRIVE_CRUISE_COUNTS_10MS * 100.0f * RM_COUNT_M;
    const float bend = CAR_DRIVE_MIN_COUNTS_10MS * 100.0f * RM_COUNT_M;
    float ceiling = sqrtf(bend*bend + gain*(cruise*cruise-bend*bend));
    return fminf(ceiling,normal + align*(cruise-normal));
}

/* Follow the observed near strip on ordinary straights and bends.
 * Use only the continuous part before a junction. Never append
 * a junction centre or branch to this candidate. A short bright speck, a
 * distant parallel lane or a broken strip cannot authorize further motion. */
static uint8_t rm_line_command(const line_follow_setpoint_t *next,
                               pure_pursuit_command_t *cmd)
{
    /* A weak fit on the approach or in the loop may still have a
     * single, well observed near strip. Never select a branch here. */
    uint8_t loop = (rm.state == RM_HEX_IN ||
                    (rm.state == RM_HEX_LOOP && rm.visit >= 34U)) &&
                   rm.hits < 3U && !hx.candidate && !hx.locked &&
                   next->diag.pixel_count >= 8U && !next->diag.exit_mask &&
                   !next->diag.locked_exit && next->diag.junction_x_m < 0.0f;
    if ((!loop && (rm.state != RM_TRACK || rm.visit >= 32U)) ||
        (next->diag.junction_x_m > 0.0f &&
         (rm.state != RM_TRACK || next->diag.junction_x_m < .21f)) || next->diag.jump_state ||
        next->diag.reason == STOP_EXIT_LOST || next->diag.reason == STOP_ROUTE_MISMATCH)
        return 0U;
    size_t n = next->diag.ground_count;
    if (n > next->diag.pixel_count) n = next->diag.pixel_count;
    if (n < 5U || ground_path[0].x > .105f || fabsf(ground_path[0].y) > .110f)
        return 0U;
    size_t used = 1U;
    float far = 0.0f, length = 0.0f;
    while (used < n)
    {
        float x = ground_path[used].x, y = ground_path[used].y;
        float dx = x-ground_path[used-1U].x, dy = y-ground_path[used-1U].y;
        float gap2 = dx*dx+dy*dy;
        if (gap2 > .052f*.052f || x > .275f) break;
        length += sqrtf(gap2);
        far = fmaxf(far, x);
        ++used;
        if (x >= .19f) break;
    }
    if (used < 5U || far < .110f || length < .047f) return 0U;
    if (loop && (used < 8U || far < .135f || fabsf(ground_path[0].y) > .075f))
        return 0U;
    pure_pursuit_state_t state = {0};
    pure_pursuit_config_t cfg = pursuit_cfg;
    cfg.lookahead_m = .160f;
    cfg.cruise_speed_mps = cfg.junction_speed_mps = rm_line_speed(next,n,used);
    if (pure_pursuit_update(&state,&cfg,ground_path,used,NULL,cmd) != PURE_PURSUIT_TRACK)
        return 0U;
    if (rm.hits >= 5U && cmd->aim_x*cmd->aim_x+cmd->aim_y*cmd->aim_y < .14f*.14f)
        return 0U; /* A truncated near trace needs a longer rescan. */
    return cmd->aim_x >= .082f && fabsf(cmd->aim_y) < .145f &&
           sq_pixel(cmd->aim_x,cmd->aim_y) == 1;
}

/* On a steep diagonal, a narrow strip can be wider than 36 pixels in a
 * horizontal cut. Verify its thickness in the ground plane across the
 * strip. A real T, a wide patch or a second near lane is not a diagonal. */
static uint8_t rm_diagonal(ipm_ground_point_t start, ipm_ground_point_t end)
{
    float dx = end.x-start.x, dy = end.y-start.y;
    if (dx < .042f || fabsf(dy) < .070f) return 0U;
    float inv = .026f/sqrtf(dx*dx+dy*dy);
    int thin = 0;
    for (int k=1; k<=5; ++k)
    {
        float t = k/6.0f, x = start.x+t*dx, y = start.y+t*dy;
        if (sq_pixel(x,y) != 1) return 0U;
        if (sq_pixel(x-dy*inv,y+dx*inv) == 0 && sq_pixel(x+dy*inv,y-dx*inv) == 0)
            ++thin;
    }
    return thin >= 3;
}

/* Re-read connected cuts independently of the junction detector. Only a
 * proved diagonal may overrule the ambiguous left+right mask (no straight).
 * This path is disabled for the hexagon, entry locks and terminal strip. */
static uint8_t rm_rescan_bend(const line_follow_setpoint_t *next,
                              pure_pursuit_command_t *cmd)
{
    if (rm.state != RM_TRACK || rm.visit >= 32U) return 0U;
    uint8_t wide = next->diag.wide_rejects &&
                   (!next->diag.exit_mask ||
                    next->diag.exit_mask == (PURE_PURSUIT_EXIT_LEFT | PURE_PURSUIT_EXIT_RIGHT));
    /* At the very bottom an oblique single strip may be reported as a
     * left+right junction before the detector counts any wide rows.
     * The same long, narrow diagonal test below is still mandatory. */
    if (next->diag.exit_mask==(PURE_PURSUIT_EXIT_LEFT|PURE_PURSUIT_EXIT_RIGHT) &&
        next->diag.pixel_count<=3U && !next->diag.locked_exit &&
        next->diag.junction_x_m>0 && next->diag.junction_x_m<.090f)
        wide=1U;
    if (!wide && (!next->diag.pixel_count ||
        points[0].row < MT9V03X_1_H-12U || next->diag.junction_x_m > 0.0f))
        return 0U;
    int center = wide ? MT9V03X_1_W/2 : points[0].col;
    int lo = wide ? 0 : center-24, hi = wide ? MT9V03X_1_W-1 : center+24;
    int count = 0;
    ipm_ground_point_t start_point = {0}, aim = {0};
    /* Ignore the last two extra rows when a bottom reflection has
     * cut an unbranched trace down to three points or fewer. */
    int crop = next->diag.pixel_count<=3U && !next->diag.exit_mask &&
               !next->diag.locked_exit ? 13 : 11;
    for (int row = MT9V03X_1_H-(wide ? 1 : crop); row >= 60; --row)
    {
        int best=1000, left=0, right=0;
        for (int u=lo>1 ? lo-1 : 0; u<=hi+1 && u<(int)MT9V03X_1_W; ++u)
        {
            if (frame_copy[row][u] <= LINE_WHITE_THRESHOLD) continue;
            int start=u;
            while (start && frame_copy[row][start-1] > LINE_WHITE_THRESHOLD) --start;
            while (u+1 < (int)MT9V03X_1_W && frame_copy[row][u+1] > LINE_WHITE_THRESHOLD) ++u;
            int width = u-start+1;
            if (!start || u+1 == (int)MT9V03X_1_W || width < 4 || width > (wide ? 68 : 40)) continue;
            if (wide && best != 1000)
            {
                /* Stop before a split. Only the unambiguous prefix may
                 * contribute to the measured target below. */
                best = 1000;
                break;
            }
            int err = abs((start+u)/2-center);
            if (err < best) { best=err; left=start; right=u; }
        }
        if (best > (count ? 10 : wide ? 64 : 22)) break;
        lo=left;
        hi=right;
        center=(lo+hi)/2;
        ++count;
        if ((count-1)%3) continue;
        ipm_ground_point_t p;
        if (ipm_uv_to_ground(.5f*(lo+hi),(float)row,&p) != IPM_OK) return 0U;
        if (fabsf(p.y) > (count==1 ? .105f : .14f)) break;
        if (count==1) start_point=p;
        aim=p;
        if (aim.x*aim.x+aim.y*aim.y >= .155f*.155f) break;
    }
    if (count < 16 || aim.x < .110f || sq_pixel(aim.x,aim.y) != 1) return 0U;
    if (wide && (count < 22 || !rm_diagonal(start_point,aim))) return 0U;
    *cmd = route_aim(.225f,aim.x,aim.y);
    return 1U;
}

/* For an underconstrained fit, advance only the last observed aim. Check
 * its new position and a short piece of tape in the CURRENT frame. This
 * never renews the observation timer or authorizes a new branch. */
static uint8_t rm_track_bridge(line_follow_setpoint_t *next)
{
    if (rm.last_aim.x <= 0.0f || next->diag.exit_mask) return 0U;
    float co = cosf(rm.da), si = sinf(rm.da);
    float px = rm.last_aim.x-rm.ds, py = rm.last_aim.y;
    float x = co*px+si*py, y = co*py-si*px;
    if (x < .070f || fabsf(y) > .155f || sq_pixel(x,y) != 1) return 0U;
    int across = sq_pixel(x,y-.010f)==1 && sq_pixel(x,y+.010f)==1;
    int along = sq_pixel(x-.010f,y)==1 && sq_pixel(x+.010f,y)==1;
    if (!across && !along) return 0U;
    next->command = route_aim(.16f,x,y);
    next->status=PURE_PURSUIT_TRACK;
    next->diag.locked_exit=0U;
    next->diag.reason=STOP_NONE;
    rm.last_aim=(ipm_ground_point_t){x,y};
    return 1U;
}

/* A reliable local strip remains usable even if the estimated map drifts.
 * Do not apply that rule at a fork or during a locked exit. */
static void rm_follow_line(line_follow_setpoint_t *next, pure_pursuit_command_t cmd,
                           uint8_t matched)
{
    if (matched) rm.unmatched = 0.0f;
    else rm.unmatched += fabsf(rm.ds);
    if (rm.state == RM_TRACK && rm.visit >= 3U && rm.visit <= 31U &&
        rm.unmatched > ((rm.visit == 3U || rm.visit == 31U) ? .115f : .55f) &&
        next->diag.junction_x_m < 0.0f && sq_pixel(cmd.aim_x,cmd.aim_y)==1)
    {
        /* Long straights can lose their fit well before the first bend.
         * Anchor to this same leg only; never infer a junction or a lap. */
        unsigned v = rm.visit;
        rm_start(v,rm.s-route_map[v].s);
        rm.unmatched = 0.0f;
    }
    /* hx_acquire and the lap limits still own the return fork. A long
     * mismatch on a verified single strip is not itself a stop reason. */
    rm.flags = (uint8_t)((rm.flags & RM_ODOM) | RM_VISION | RM_LINE);
    next->command = cmd;
    next->status = PURE_PURSUIT_TRACK;
    next->diag.locked_exit = 0U;
    next->diag.reason = STOP_NONE;
}

/* Once the return fork is confirmed, map progress no longer owns steering.
 * A straight exit, the L bend and the first square crossing are three
 * different physical landmarks. Never hand over by map distance alone. */
static void rm_hex_exit(line_follow_setpoint_t *next, float ds, float da)
{
    uint8_t res;
    rm.flags = RM_ODOM | RM_EXIT | RM_BAR;
    if (!hx.corner)
    {
        res = hx_follow(next,ds,da,rm.ms);
        rm.hits = hx.hits;
        rm.s = fmaxf(rm.s,route_map[39].s + hx.along - .16f);
        if (res == 1U)
        {
            hx.corner = 1U;
            route_corner_reset();
        }
    }
    else
    {
        res = route_corner_update(next,ds,da,rm.ms);
        rm.hits = corner_state.hits;
        rm.s = fminf(route_map[41].s-.42f,rm.s + fmaxf(ds,0.0f));
        if (corner_state.phase >= 2U)
        {
            rm.visit = 40U;
            rm.s = fmaxf(rm.s,route_map[40].s);
        }
        if (res == 1U)
        {
            /* Keep the observed axis across the handover. The square task
             * must see the bar again before it can count the crossing. */
            route_square_reset();
            if (corner_state.entry_x > 0.0f)
            {
                sq_state.slope = corner_state.lane_slope;
                sq_state.offset = corner_state.lane_offset;
                sq_state.axis_hits = corner_state.hits;
                sq_state.bar_x = corner_state.entry_x;
                sq_state.first_seen = 1U;
                sq_state.last_seen_ms = rm.ms;
            }
            reset_observation();
            near_col = -1;
            pursuit_state = (pure_pursuit_state_t){0};
            rm.s = route_map[41].s - .42f;
            rm_set(RM_SQUARE_IN);
        }
    }
    if (res == 2U) rm_stop(next,next->diag.reason);
    else if (next->status != PURE_PURSUIT_STOP)
        rm.flags |= rm.hits ? RM_VISION : RM_PREDICT;
}

/* If neither preview is usable, a short measured prefix may still cover
 * a sharp bend. Reject gaps, appended exits and isolated specks. */
static uint8_t rm_near_trace(const line_follow_setpoint_t *next, pure_pursuit_command_t *cmd)
{
    if (rm.state != RM_TRACK || rm.visit >= 32U || next->diag.exit_mask ||
        next->diag.junction_x_m >= 0.0f || next->diag.pixel_count < 4U ||
        next->diag.ground_count < 4U || ground_path[0].x >= .11f ||
        fabsf(ground_path[0].y) >= .10f)
        return 0U;
    unsigned n = 1U;
    float length = 0.0f;
    while (n < next->diag.pixel_count && n < next->diag.ground_count &&
           ground_path[n].x <= .165f)
    {
        float dx = ground_path[n].x-ground_path[n-1U].x;
        float dy = ground_path[n].y-ground_path[n-1U].y;
        float gap = dx*dx + dy*dy;
        if (gap > .045f*.045f) break;
        length += sqrtf(gap);
        ++n;
    }
    float x = ground_path[n-1U].x, y = ground_path[n-1U].y;
    if (n < 4U || length < .030f || x <= .085f || fabsf(y) >= .14f ||
        sq_pixel(x,y) != 1) return 0U;
    *cmd = route_aim(.225f,x,y);
    return 1U;
}

/* A right angle may cover most of the image width while remaining
 * entirely below the forward lookahead. Reuse the connected column
 * tracer from the line detector on that one case, after both normal
 * targets failed. A fork, far map-only estimate or a missing image
 * cannot provide this target. */
static uint8_t rm_crosswise_bend(const line_follow_setpoint_t *next, pure_pursuit_command_t *cmd)
{
    if (rm.state!=RM_TRACK || rm.visit>31U || !rm.valid ||
        !rm.seen || rm.ms-rm.seen_ms>80U || next->diag.exit_mask ||
        next->diag.locked_exit || next->diag.jump_state || next->diag.junction_x_m>=0.0f ||
        (next->diag.reason!=STOP_NONE && next->diag.reason!=STOP_NO_LINE &&
         next->diag.reason!=STOP_NO_TARGET)) return 0U;

    unsigned n=next->diag.ground_count;
    if (n>next->diag.pixel_count) n=next->diag.pixel_count;
    int direction;
    if (n>=7U)
    {
        float dy=ground_path[n-1U].y-ground_path[0].y;
        if (fabsf(dy)<.080f || fabsf(ground_path[0].y)>.045f || ground_path[0].x>.085f)
            return 0U;
        direction=dy<0 ? 1 : -1;
        for (unsigned i=1; i<n; ++i)
            if (ground_path[i].x>.110f ||
                direction*(ground_path[i].y-ground_path[i-1U].y)>.004f) return 0U;
    }
    else
    {
        if (rm.visit<11U || next->diag.pixel_count || !next->diag.wide_rejects || rm.ms-rm.seen_ms>40U ||
            rm.last_aim.x<=0 || rm.last_aim.x>.110f || fabsf(rm.last_aim.y)<.08f) return 0U;
        direction=rm.last_aim.y<0 ? 1 : -1;
    }
    if (direction*rm.last_aim.y>.045f) return 0U;

    float u,v;
    if (ipm_ground_to_uv(.080f,0.0f,&u,&v)!=IPM_OK) return 0U;
    int centre=(int)(u+.5f);
    int col=centre+direction*36, opposite=centre-direction*36;
    if (n>=7U && direction*((int)points[0].col-centre)>8)
    {
        col=(int)points[0].col+direction*28;
        if (col<40) col=40;
        if (col+40>=(int)MT9V03X_1_W) col=(int)MT9V03X_1_W-41;
    }
    if (col<40 || col+40>=(int)MT9V03X_1_W || opposite<0 || opposite>=(int)MT9V03X_1_W)
        return 0U;
    /* The sampled arm has to run back toward the incoming line and
     * continue outwards. Do not select either side of a transverse bar. */
    int top=-1, bottom=-1;
    for (int row=84; row<(int)MT9V03X_1_H; ++row)
    {
        if (frame_copy[row][opposite]>LINE_WHITE_THRESHOLD) return 0U;
        if (frame_copy[row][col]<=LINE_WHITE_THRESHOLD) continue;
        if (top<0) top=row;
        else if (row!=bottom+1) return 0U;
        bottom=row;
    }
    if (top<=84 || bottom-top<5 || bottom-top>17) return 0U;
    line_point_t seed={(uint16_t)col,(uint16_t)((top+bottom)/2)}, path[8];
    if (line_trace_exit(frame_copy,seed,-direction,path,3U)!=3U ||
        line_trace_exit(frame_copy,seed,direction,path,8U)!=8U ||
        direction*((int)path[7].col-col)<40) return 0U;
    for (unsigned i=0; i<8U; ++i)
        if (abs((int)path[i].row-(int)seed.row)>18) return 0U;
    ipm_ground_point_t p;
    if (ipm_point_to_ground(&path[3],&p)!=IPM_OK || sq_pixel(p.x,p.y)!=1) return 0U;
    *cmd=route_aim(.225f,p.x,p.y);
    return 1U;
}

/* Follow only a measured prefix before an unresolved intersection. Never
 * take appended exit points or alter the lap, map index or branch lock. */
static uint8_t rm_before_fork(const line_follow_setpoint_t *next, pure_pursuit_command_t *cmd)
{
    float j=next->diag.junction_x_m;
    uint8_t mask=next->diag.exit_mask;
    uint8_t approach = rm.state==RM_TRACK && rm.visit<32U;
    /* On the first image of the return junction, stay on the incoming
     * tape while hx_acquire waits for the second matching observation. */
    uint8_t returning = rm.state==RM_HEX_LOOP && hx.candidate && !hx.locked;
    if ((!approach && !returning) || !rm.valid || !rm.seen || rm.ms-rm.seen_ms>100U ||
        rm.hits>=3U || j<.125f || j>.210f || !(mask&(mask-1U)) ||
        next->diag.jump_state || (next->diag.locked_exit && !(mask&next->diag.locked_exit)) ||
        (next->diag.reason!=STOP_NONE && next->diag.reason!=STOP_NO_TARGET &&
         next->diag.reason!=STOP_NO_LINE)) return 0U;
    unsigned n=next->diag.pixel_count;
    if (n>next->diag.ground_count) n=next->diag.ground_count;
    if (n<5U || ground_path[0].x>.085f || fabsf(ground_path[0].y)>.065f ||
        points[0].row>=MT9V03X_1_H || points[0].col>=MT9V03X_1_W ||
        frame_copy[points[0].row][points[0].col]<=LINE_WHITE_THRESHOLD) return 0U;
    float end=fminf(.165f,j-.020f);
    unsigned k=0;
    for (unsigned i=1U; i<n && ground_path[i].x<=end; ++i)
    {
        ipm_ground_point_t a=ground_path[i-1U], b=ground_path[i];
        float dx=b.x-a.x, dy=b.y-a.y;
        if (dx<=0.0f || dx*dx+dy*dy>.032f*.032f || fabsf(dy)>1.65f*dx ||
            sq_pixel(b.x,b.y)!=1 || sq_pixel(.5f*(a.x+b.x),.5f*(a.y+b.y))!=1) break;
        k=i;
    }
    ipm_ground_point_t p=ground_path[k];
    if (k<4U || p.x<.100f || p.x-ground_path[0].x<.038f || fabsf(p.y)>.07f)
        return 0U;
    *cmd=route_aim(.205f,p.x,p.y);
    return 1U;
}

/* Steering after localization and special junction handling. */
static void rm_select_track(line_follow_setpoint_t *next)
{
    pure_pursuit_command_t line_cmd = {0};
    uint8_t line_ok = rm_line_command(next, &line_cmd);
    if (!line_ok) line_ok = rm_rescan_bend(next,&line_cmd);
    uint8_t map_ok = rm.hits >= 3U && rm_drive(next);
    uint8_t incoming_lock = 0U;
    if (!map_ok && !line_ok && rm_before_fork(next,&line_cmd))
    {
        line_ok = 1U;
        incoming_lock = next->diag.locked_exit;
    }
    if (!map_ok && !line_ok) line_ok = rm_near_trace(next,&line_cmd);
    if (!map_ok && !line_ok) line_ok = rm_crosswise_bend(next,&line_cmd);
    if (rm.hits >= 3U || line_ok)
    {
        rm.seen = 1U;
        rm.missed = 0;
        rm.seen_ms = rm.ms;
        rm.flags |= RM_VISION;
    }
    else
    {
        rm.missed += fabsf(rm.ds);
        if (rm.seen && rm.ms-rm.seen_ms <= 80U && rm.missed <= .022f)
        {
            rm.flags |= RM_PREDICT;
            if (rm.state == RM_TRACK)
            {
                if (rm_track_bridge(next)) return;
            }
            else if (rm_drive(next)) return;
        }
        next->command = (pure_pursuit_command_t){0};
        next->status = PURE_PURSUIT_STOP;
        next->diag.reason = STOP_NO_LINE;
        if (rm.seen && rm.ms-rm.seen_ms > 300U) rm_stop(next, STOP_NO_LINE);
        return;
    }

    if (line_ok)
    {
        /* The map still measures progress. Its agreement affects the
         * position correction, never the steering of a verified strip. */
        float error = fabsf(next->command.aim_y * line_cmd.aim_x -
                            next->command.aim_x * line_cmd.aim_y);
        uint8_t matched = map_ok && rm.hits >= 3U && error < .0050f;
        if (!matched || rm.hits <= 4U) rm.hold_line = 4U;
        else if (rm.hold_line) --rm.hold_line;
        rm_follow_line(next, line_cmd, matched);
        if (incoming_lock) next->diag.locked_exit = incoming_lock;
        return;
    }
    if (!map_ok)
    {
        if (rm.state == RM_TRACK)
        {
            next->command = (pure_pursuit_command_t){0};
            next->status = PURE_PURSUIT_STOP;
            next->diag.reason = STOP_NO_TARGET;
            return;
        }
        rm_stop(next, STOP_ROUTE_MISMATCH);
        return;
    }
    rm.unmatched = 0.0f;
}

static void rm_map_update(line_follow_setpoint_t *next)
{
    if (hx.locked)
    {
        rm_hex_exit(next,rm.ds,rm.da);
        return;
    }
    rm_locate();
    if (rm.s >= route_map[34].s-.045f) rm_set(RM_HEX_LOOP);
    else if (rm.s >= route_map[32].s-.03f) rm_set(RM_HEX_IN);
    if (rm.state >= RM_HEX_IN)
    {
        if (hx_acquire(next,rm.ds,rm.da,rm.ms))
        {
            rm_set(RM_HEX_OUT);
            rm.visit = 39U;
            rm.s = route_map[39].s;
            rm_hex_exit(next,0.0f,0.0f);
            return;
        }
        /* Do not permit another full lap if the fork never materializes. */
        if (hx.trip > 2.35f || hx.yaw > 8.65f || rm.visit >= 40U)
        {
            rm_stop(next,STOP_ROUTE_MISMATCH);
            return;
        }
    }
    rm_select_track(next);
}

static void rm_square_update(line_follow_setpoint_t *next)
{
    uint8_t old = route_square_phase();
    uint8_t entering = route_square_entry_active();
    next->diag.status = (uint8_t)next->status;
    route_square_update(next, rm.ds, rm.da, rm.ms);
    uint8_t phase = route_square_phase();
    rm_set((uint8_t)(RM_SQUARE_IN + phase));
    if (phase == SQ_GUARD || phase == SQ_FINISHED) rm.reason = next->diag.reason;
    if (phase == SQ_APPROACH)
    {
        rm.s += rm.ds;
        rm.hits = sq_state.first_seen;
        if (rm.s > route_map[41].s+.12f) rm_stop(next,STOP_ROUTE_MISMATCH);
    }
    else
    {
        if (old == SQ_APPROACH) rm.s = route_map[41].s-.15f;
        rm.s = fmaxf(rm.s,route_map[41].s-.15f+route_square_trip());
        rm.hits = phase == SQ_LOOP ? sq_state.first_seen :
            sq_state.tracked > 255U ? 255U : sq_state.tracked ? (uint8_t)sq_state.tracked : sq_state.confirm;
        if (phase == SQ_FINISHED) rm.visit = 46U;
        else if (phase == SQ_LOCKED)
        {
            rm.visit = 45U;
            /* Expose progress along the short exit while the cap is hidden. */
            if (sq_state.tail)
            {
                float left=fmaxf(sq_state.dx,sq_state.tail_floor-sq_state.trip);
                rm.s = fmaxf(rm.s,route_map[46].s - fmaxf(0.0f,left));
            }
        }
        else if (phase != SQ_GUARD)
            rm.visit = (uint8_t)(41U + (sq_state.turn < -.8f) +
                (sq_state.turn < -2.35f) + (sq_state.turn < -3.93f));
        rm.s = fmaxf(rm.s,route_map[rm.visit].s);
    }
    if (entering)
    {
        rm.hits = sq_state.axis_hits;
        if (next->status != PURE_PURSUIT_STOP)
            rm.flags |= RM_EXIT | (sq_state.predicted ? RM_PREDICT : RM_VISION);
        return;
    }
    if ((phase == SQ_LOCKED || phase == SQ_FINISHED) && sq_state.lost_frames)
        rm.flags |= RM_PREDICT;
    else if ((phase == SQ_LOCKED && !sq_state.lost_frames) ||
             (phase <= SQ_SEARCH && next->diag.ground_count >= 2U))
        rm.flags |= RM_VISION;
    if (phase == SQ_LOCKED || phase == SQ_FINISHED) rm.flags |= RM_EXIT;
}

static void route_publish(line_follow_setpoint_t *next)
{
#if LINE_FOLLOW_IMAGE_TX_ENABLE
    uint32_t route_start = IfxStm_getLower(&MODULE_STM0);
    next->diag.detect_us = detect_started ? line_elapsed_us(route_start - detect_start) : 0U;
#endif
    line_follow_stop_reason_t reason = next->diag.reason;
    if (rm.state >= RM_FINISH) rm_stop(next,rm.reason);
    else if (reason == STOP_CAMERA_TIMEOUT || reason == STOP_CONTROL_TIMEOUT ||
             reason == STOP_CAMERA_NOT_READY || reason == STOP_INVALID_PARAM ||
             reason == STOP_IPM_FAILED) rm_stop(next,reason);
    else if (!rm.valid) rm_stop(next,STOP_INVALID_PARAM);
    else if (rm.state < RM_SQUARE_IN) rm_map_update(next);
    else rm_square_update(next);

    /* A brief miss is retried, never restart after a prolonged stationary
     * loss. Keep startup waiting for its first usable frame as before. */
    if (rm.state == RM_TRACK)
    {
        if (next->status != PURE_PURSUIT_STOP)
        {
            rm.last_drive_ms = rm.ms;
            if (!(rm.flags & RM_PREDICT))
            {
                float x = next->command.aim_x, y = next->command.aim_y;
                rm.last_aim = sq_pixel(x,y) == 1 ? (ipm_ground_point_t){x,y} :
                                                   (ipm_ground_point_t){0};
            }
        }
        else
        {
            rm.last_aim = (ipm_ground_point_t){0};
            if (rm.seen && rm.ms-rm.last_drive_ms > 300U)
                rm_stop(next,next->diag.reason);
        }
    }

    /* status and wheel targets are filled only by the control interrupt. */
    next->diag.status = 0U;
    next->diag.route_state = rm.state;
    next->diag.route_visit = rm.visit;
    next->diag.route_hits = rm.hits;
    next->diag.route_flags = rm.flags;
    /* Repeat the cause even if the transition frame never reached the PC. */
    if (rm.state == RM_GUARD && rm.visit == 45U && rm.reason == STOP_EXIT_LOST)
        next->diag.route_flags |= sq_state.tail_guard;
    next->diag.route_progress_cm = (uint16_t)(100.0f*fminf(route_map[46].s,rm.s)+.5f);
    uint32_t age = rm.ms - rm.state_ms;
    next->diag.route_age_ms = age > 65535U ? 65535U : (uint16_t)age;
#if LINE_FOLLOW_IMAGE_TX_ENABLE
    uint32_t done = IfxStm_getLower(&MODULE_STM0);
    next->diag.route_us = line_elapsed_us(filter_ticks + (done - route_start));
    next->diag.work_us = line_elapsed_us(done - work_start);
#endif
    publish_setpoint(next);
}

#endif /* ROUTE_MEMORY_H_INCLUDED */
