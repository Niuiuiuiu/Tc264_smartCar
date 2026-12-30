#ifndef ROUTE_HEX_H_INCLUDED
#define ROUTE_HEX_H_INCLUDED

/* CPU0 only. Visits 33 and 39 meet at the very same tape junction.
 * Arm on net forward travel AND left rotation. On the return, the upper
 * straight has two collinear arms, the diagonal back into the loop does not. */
typedef struct {
    float trip, yaw, x, y, angle, along, missing;
    uint32_t seen_ms;
    uint8_t candidate, locked, aligned, corner, hits;
} route_hex_state_t;

static route_hex_state_t hx;

static uint8_t rc_exit_axis(float *slope, float *offset)
{
    if (!hx.locked || !hx.corner || hx.hits<5U || fabsf(hx.angle)>.68f)
        return 0U;
    *slope=tanf(hx.angle);
    *offset=hx.y-hx.x*(*slope);
    return hx.hits;
}

static void route_hex_reset(void)
{
    hx = (route_hex_state_t){0};
}

static void hx_predict(float ds, float da)
{
    float co = cosf(da), si = sinf(da);
    float x = hx.x - ds*cosf(.5f*da), y = hx.y - ds*sinf(.5f*da);
    hx.x = x*co + y*si;
    hx.y = y*co - x*si;
    hx.angle -= da;
}

/* The reported junction centre is a seed. A merged pair of diagonal
 * strips can displace it by several cm. Check the opposite arm too, well
 * beyond the merge. Only run this bounded search on a returning fork. */
static uint8_t hx_find_bar(const ipm_ground_point_t *j, float *x, float *y, float *angle)
{
    float best = 0.0f;
    float co = .81915204f, si = .57357644f; /* 35 through 110 degrees */
    for (int i = 0; i <= 15; ++i)
    {
        for (int k = -6; k <= 6; ++k)
        {
            float d = .006f*k;
            float px = j->x - d*si, py = j->y + d*co;
            if (sq_pixel(px,py) != 1 ||
                sq_pixel(px+.075f*co,py+.075f*si) != 1 ||
                sq_pixel(px-.055f*co,py-.055f*si) != 1) continue;
            int out = 0, back = 0;
            for (int t = 0; t < 7; ++t)
            {
                float s = .035f + t*.020f;
                out += sq_pixel(px+s*co,py+s*si) == 1;
                back += sq_pixel(px-s*co,py-s*si) == 1;
            }
            if (out < 5 || back < 3 || out + back < 10) continue;
            float score = (float)(out + back) - 12.0f*fabsf(d);
            if (score > best)
            {
                best = score;
                *x = px;
                *y = py;
                *angle = (35 + 5*i)*.0174532925f;
            }
        }
        float next_co = co*.996194698f - si*.087155743f;
        si = si*.996194698f + co*.087155743f;
        co = next_co;
    }
    return best > 0.0f;
}

/* Use only the return fork. A left/right mask alone is not a lock. */
static uint8_t hx_acquire(const line_follow_setpoint_t *next, float ds, float da, uint32_t ms)
{
    hx.trip += ds;
    hx.yaw += da;
    uint8_t mask = next->diag.exit_mask;
    uint8_t prev = hx.candidate;
    hx.candidate = 0U;
    if (hx.trip < .72f || hx.yaw < 1.45f || !junction_result.valid ||
        !(mask & (mask-1U)) || next->diag.junction_x_m < .080f ||
        next->diag.junction_x_m > .255f) return 0U;
    ipm_ground_point_t j;
    float x=0, y=0, angle=0;
    if (ipm_point_to_ground(&junction_result.center,&j) != IPM_OK ||
        fabsf(j.y) > .16f || !hx_find_bar(&j,&x,&y,&angle)) return 0U;
    if (prev)
    {
        hx_predict(ds,da);
        if (ms-hx.seen_ms <= 65U && fabsf(angle-hx.angle) < .26f &&
            fabsf(x-hx.x) < .044f && fabsf(y-hx.y) < .045f)
            hx.locked = 1U;
    }
    hx.candidate = !hx.locked;
    hx.x = x;
    hx.y = y;
    hx.angle = angle;
    hx.seen_ms = ms;
    return hx.locked;
}

/* Prefer a long straight run, especially its far half. During the merge
 * the inner diagonal touches the top tape, so short near cuts alone can
 * pull a least-squares fit onto the wrong branch. */
static uint8_t hx_refine(void)
{
    float peak = -100.0f, angle = hx.angle, off=0;
    float co = cosf(hx.angle), si = sinf(hx.angle);
    float along = hx.x*co + hx.y*si;
    float c = cosf(hx.angle-.24f), s = sinf(hx.angle-.24f);
    uint8_t best = 0U;
    for (int i = -4; i <= 4; ++i)
    {
        for (int k = -4; k <= 4; ++k)
        {
            float d = .007f*k, px=hx.x-d*s, py=hx.y+d*c;
            int hits = 0, far = 0;
            float score = -5.0f*fabsf(.06f*i) - 60.0f*fabsf(d);
            for (int t=0; t<10; ++t)
            {
                float f = .095f + t*.026f - along;
                if (f < .045f) continue;
                if (sq_pixel(px+c*f,py+s*f) == 1)
                {
                    ++hits;
                    if (t>=5) ++far;
                    score += t>=5 ? 1.5f : 1.0f;
                    if (sq_pixel(px+c*f-.007f*s,py+s*f+.007f*c)==1) score+=.36f;
                    if (sq_pixel(px+c*f+.007f*s,py+s*f-.007f*c)==1) score+=.36f;
                }
            }
            if (far>=2 && hits>=5 && score>peak)
            {
                peak = score;
                angle = hx.angle+.06f*i;
                off = d;
                best = (uint8_t)hits;
            }
        }
        float tmp = c*.99820054f-s*.05996401f;
        s = s*.99820054f+c*.05996401f;
        c = tmp;
    }
    hx.hits = best;
    hx.angle = angle;
    hx.x -= off*sinf(angle);
    hx.y += off*cosf(angle);
    return best;
}

/* Aiming along the upper tape matters: in the camera it is initially on
 * the left, then rotates to straight ahead. Never reacquire the diagonal.
 * Return 1 only after clearing the branch, 2 for a latched stop. */
static uint8_t hx_follow(line_follow_setpoint_t *next, float ds, float da, uint32_t ms)
{
    float last_x=hx.x, last_y=hx.y, last_angle=hx.angle;
    hx_predict(ds,da);
    hx.along += fabsf(ds);
    uint8_t fit = hx_refine();
    if (!fit && hx.along > .01f)
    {
        /* During a pivot, wheel slip can shift the predicted tape away
         * from the image. Try the previous measured axis once, requiring
         * the same long strip in the current frame. */
        float x=hx.x, y=hx.y, a=hx.angle;
        hx.x=last_x-ds;
        hx.y=last_y;
        hx.angle=last_angle;
        fit=hx_refine();
        if (!fit) { hx.x=x; hx.y=y; hx.angle=a; }
    }
    if (fit)
    {
        hx.missing = 0.0f;
        hx.seen_ms = ms;
    }
    else
    {
        hx.hits = 0U;
        hx.missing += fabsf(ds);
        /* Odom may bridge a weak long fit, never a completely lost tape. */
        float c = cosf(hx.angle), s = sinf(hx.angle);
        int near_hits = 0;
        for (int k=1; k<=8; ++k)
        {
            float along = k*.025f - hx.x*c - hx.y*s;
            near_hits += sq_pixel(hx.x+along*c,hx.y+along*s) == 1;
        }
        if (near_hits < 3 || ms-hx.seen_ms > 65U || hx.missing > .024f)
            return rc_stop(next,STOP_EXIT_LOST);
    }
    float co = cosf(hx.angle), si = sinf(hx.angle);
    float t = hx.x*co + hx.y*si;
    float e = hx.y*co - hx.x*si;
    float look = fmaxf(.170f,t+.065f);
    float ax = look*co - e*si, ay = look*si + e*co;
    if (ax < .044f || hx.along > .72f || fabsf(e) > .245f ||
        hx.angle < -.85f || hx.angle > 2.08f)
        return rc_stop(next,STOP_ROUTE_MISMATCH);
    sq_steer(next, .25f, ax, ay);
    /* A lateral offset after a pivot can prevent the 5 cm alignment
     * test from ever firing. A visible L intersection ahead gives a more
     * direct handoff. The corner controller confirms it again before yawing. */
    if (hx.hits >= 5U && hx.along > .19f && fabsf(hx.angle) < .68f)
    {
        float m=0,b=0,far_x=0,k=0,c=0,near_y=0,far_y=0,cx=0,cy=0;
        if (sq_fit_lane(&m,&b,&far_x,0U) >= 8 &&
            rc_left_fit(&k,&c,&near_y,&far_y) >= 8 &&
            rc_corner(m,b,k,c,far_y,&cx,&cy) && cx < .365f &&
            fabsf(m*ax+b-ay) < .036f)
            return 1U;
    }
    if (hx.hits && hx.along >= .13f && t < .005f &&
        fabsf(hx.angle) < .34f && fabsf(e) < .050f)
    {
        if (++hx.aligned >= 2U) return 1U;
    }
    else hx.aligned = 0U;
    return 0U;
}

#endif /* ROUTE_HEX_H_INCLUDED */
