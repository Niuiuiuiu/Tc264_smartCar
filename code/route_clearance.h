#ifndef ROUTE_CLEARANCE_H_INCLUDED
#define ROUTE_CLEARANCE_H_INCLUDED

/* Private to the CPU0 route task. A point seen 6 cm ahead is not under a
 * wheel yet. Carry short observed tape segments backwards with the measured
 * encoder increments until they actually span a wheel row. Never extend a
 * tangent across a corner, or use a map point to certify tyre clearance. */
#define CL_HISTORY 24U
#define CL_PIVOT_K (2.0f*(1.0f-CAR_PIVOT_ENTER_RATIO)/((1.0f+CAR_PIVOT_ENTER_RATIO)*CAR_EFFECTIVE_TRACK_WIDTH_M))
typedef struct {
    ipm_ground_point_t a, b;
    float half_width, rotation;
    uint32_t ms;
    uint8_t valid;
} cl_strip_t;

typedef struct {
    float y, gap, min_y, max_y;
    unsigned count;
    uint8_t ambiguous;
} cl_cross_t;

static struct {
    cl_strip_t history[CL_HISTORY];
    unsigned cursor;
    uint8_t active, caution;
    uint16_t frames, both, risk;
} cl;

static void clearance_reset(void)
{
    memset(&cl,0,sizeof(cl));
}

/* Use only the original near trace, never a path appended by junction
 * selection. A wide bar, a gap, or a reversal ends the measured segment. */
static unsigned cl_observe(const line_follow_setpoint_t *next, cl_strip_t *strip)
{
    unsigned n = next->diag.pixel_count;
    if (n > next->diag.ground_count) n = next->diag.ground_count;
    if (n < 4U || next->diag.jump_state >= 2U ||
        ground_path[0].x > .090f || fabsf(ground_path[0].y) > .115f) return 0U;
    ipm_ground_point_t a=ground_path[0], b=a;
    unsigned end=0;
    for (unsigned i=1; i<n && i<=10U; ++i)
    {
        ipm_ground_point_t q=ground_path[i];
        float dx=q.x-b.x, dy=q.y-b.y;
        if (q.x > .149f || dx < .002f || dx*dx+dy*dy > .026f*.026f ||
            (next->diag.junction_x_m > 0.0f && q.x > next->diag.junction_x_m-.024f))
            break;
        if (i>=3U && fabsf((q.y-a.y)*(b.x-a.x)-(b.y-a.y)*(q.x-a.x)) >
                       .008f*(b.x-a.x)) break;
        b=q;
        end=i;
    }
    while (end>=3U)
    {
        b=ground_path[end];
        float dx=b.x-a.x, dy=b.y-a.y;
        if (dx<.024f || fabsf(dy)>1.45f*dx) return 0U;
        unsigned i;
        for (i=1U; i<end; ++i)
            if (fabsf((ground_path[i].y-a.y)*dx - (ground_path[i].x-a.x)*dy) > .005f*dx)
                break;
        if (i==end) break;
        --end;
    }
    if (end<3U) return 0U;

    /* Estimate physical tape width perpendicular to the segment. The IPM
     * maps a single pixel row to slightly different forward distances. */
    float dx=b.x-a.x, dy=b.y-a.y;
    float inv=1.0f/sqrtf(dx*dx+dy*dy);
    float half=CAR_TAPE_HALF_M;
    for (unsigned k=1U; k<=2U; ++k)
    {
        unsigned index=(end*k)/3U;
        int u=points[index].col, row=points[index].row;
        if (u>=(int)MT9V03X_1_W || row>=(int)MT9V03X_1_H ||
            frame_copy[row][u]<=LINE_WHITE_THRESHOLD) return 0U;
        int l=u, r=u;
        while (l>0 && frame_copy[row][l-1]>LINE_WHITE_THRESHOLD) --l;
        while (r+1<(int)MT9V03X_1_W && frame_copy[row][r+1]>LINE_WHITE_THRESHOLD) ++r;
        ipm_ground_point_t left,right;
        if (!l || r+1==(int)MT9V03X_1_W ||
            ipm_uv_to_ground(l-.5f,(float)row,&left)!=IPM_OK ||
            ipm_uv_to_ground(r+.5f,(float)row,&right)!=IPM_OK) return 0U;
        float w=fabsf((left.y-right.y)*dx-(left.x-right.x)*dy)*inv;
        if (w<.012f || w>.043f) return 0U;
        half=fmaxf(half,.5f*w);
    }
    *strip=(cl_strip_t){a,b,half,0.0f,rm.ms,1U};
    return end;
}

/* Interpolate only between measured endpoints. Oblique tape occupies more
 * of the gap. Use the least favourable consistent edge, not an average
 * that could turn two different branches into a fictitious centre line. */
static void cl_cross(const cl_strip_t *line, float x, cl_cross_t *cross)
{
    /* Newest measurements arrive first. Three agreeing cuts suffice;
     * distant older cuts have accumulated more slip and yaw error. */
    if (cross->count>=3U || x<line->a.x || x>line->b.x) return;
    float dx=line->b.x-line->a.x, dy=line->b.y-line->a.y;
    if (dx<.010f || fabsf(dy)>1.8f*dx) return;
    float m=dy/dx, y=line->a.y+m*(x-line->a.x);
    float gap=CAR_TYRE_GAP_HALF_M-fabsf(y)-line->half_width*sqrtf(1.0f+m*m);
    cross->min_y=cross->count ? fminf(cross->min_y,y) : y;
    cross->max_y=cross->count ? fmaxf(cross->max_y,y) : y;
    if (cross->max_y-cross->min_y>.019f) cross->ambiguous=1U;
    if (!cross->count || gap<cross->gap) { cross->gap=gap; cross->y=y; }
    ++cross->count;
}

static void cl_advance(cl_cross_t *front, cl_cross_t *rear)
{
    /* Midpoint chord with the small-angle sinc correction. */
    float co=cosf(rm.da), si=sinf(rm.da);
    float chord=rm.ds*(1.0f-rm.da*rm.da/24.0f);
    float tx=chord*cosf(.5f*rm.da), ty=chord*sinf(.5f*rm.da);
    for (unsigned k=0U; k<CL_HISTORY; ++k)
    {
        cl_strip_t *line=&cl.history[(cl.cursor+CL_HISTORY-1U-k)%CL_HISTORY];
        if (!line->valid) continue;
        line->rotation+=fabsf(rm.da);
        if (rm.ms-line->ms>460U || line->rotation>1.10f)
        {
            line->valid=0U;
            continue;
        }
        ipm_ground_point_t a=line->a, b=line->b;
        line->a=(ipm_ground_point_t){co*a.x+si*a.y-tx,co*a.y-si*a.x+ty};
        line->b=(ipm_ground_point_t){co*b.x+si*b.y-tx,co*b.y-si*b.x+ty};
        if (fmaxf(line->a.x,line->b.x)<-.025f) { line->valid=0U; continue; }
        cl_cross(line, .5f*CAR_WHEELBASE_M,front);
        cl_cross(line,-.5f*CAR_WHEELBASE_M,rear);
    }
}

static int8_t cl_mm(float metres)
{
    float mm=rm_limit(1000.0f*metres,127.0f);
    return (int8_t)(mm+(mm>=0.0f ? .5f : -.5f));
}

/* Round a negative clearance outwards, even for a fraction of a mm. */
static int8_t cl_gap_mm(float gap)
{
    return (int8_t)floorf(rm_limit(1000.0f*gap,127.0f));
}

/* Perpendicular distance between a measured point and the proposed arc.
 * At the pivot boundary the inner wheel stops, tightening the real arc. */
static float cl_error(ipm_ground_point_t p, float k)
{
    float q=k*(p.x*p.x+p.y*p.y)-2.0f*p.y;
    return fabsf(q)/(1.0f+sqrtf(fmaxf(0.0f,1.0f+k*q)));
}

static float cl_cost(const cl_strip_t *line, float k)
{
    if (fabsf(k)>CL_PIVOT_K)
        k=copysignf(2.0f/CAR_EFFECTIVE_TRACK_WIDTH_M,k);
    return fmaxf(cl_error(line->a,k),cl_error(line->b,k));
}

/* V15: keep the V13 steering and speed schedule on normal tape.
 * A noisy wheel-row estimate is useful telemetry, not a steering target.
 * Correct only a measured, single, right-angle approach. */
static void cl_correct(line_follow_setpoint_t *next, const cl_strip_t *line, unsigned end)
{
    pure_pursuit_command_t *cmd=&next->command;
    if (!(cmd->target_vel>0.0f)) return;
    if (end && cl_cost(line,cmd->target_omega/cmd->target_vel)>
        CAR_TYRE_GAP_HALF_M-line->half_width-CAR_TAPE_RESERVE_M)
        next->diag.clearance.action|=CL_PREVIEW;
    if (rm.state==RM_TRACK && (rm.flags & RM_LINE) && !(rm.flags & (RM_EXIT|RM_PREDICT)) &&
        rm.visit>=11U && rm.visit<32U)
        (void)route_elbow_approach(next,0);
}

static void clearance_update(line_follow_setpoint_t *next)
{
    line_clearance_t *d=&next->diag.clearance;
    uint8_t approach=rm.state==RM_SQUARE_LOOP || rm.state==RM_SEEK ? (d->action & CL_AIM) : 0U;
    *d=(line_clearance_t){CL_UNKNOWN,CL_UNKNOWN,CL_UNKNOWN,CL_UNKNOWN,0U,cl.frames,cl.both,cl.risk};
    if (!rm.valid || rm.state>=RM_FINISH || next->status==PURE_PURSUIT_STOP)
    {
        if (cl.active) memset(cl.history,0,sizeof(cl.history));
        cl.active=cl.caution=0U;
        return;
    }
    cl_cross_t front={0},rear={0};
    cl_advance(&front,&rear);
    cl_strip_t line={.valid=0U};
    unsigned end=cl_observe(next,&line);
    if (end)
    {
        cl.active=1U;
        cl.history[cl.cursor]=line;
        cl.cursor=(cl.cursor+1U)%CL_HISTORY;
    }
    int f=front.count && !front.ambiguous, r=rear.count && !rear.ambiguous;
    if (f) { d->front_y=cl_mm(front.y); d->front_gap=cl_gap_mm(front.gap); }
    if (r) { d->rear_y=cl_mm(rear.y); d->rear_gap=cl_gap_mm(rear.gap); }
    if (cl.frames<UINT16_MAX)
    {
        ++cl.frames;
        if (f && r) ++cl.both;
        if ((f && front.gap<0.0f) || (r && rear.gap<0.0f)) ++cl.risk;
    }
    d->frames=cl.frames;
    d->both=cl.both;
    d->risk=cl.risk;
    if (!(rm.flags & RM_EXIT)) d->action=approach;
    cl_correct(next,&line,end);
    /* Do not switch caps when the estimate flickers in and out. Only a
     * measured low margin requests a short, fixed high-speed reduction. */
    if ((f && front.gap<CAR_TAPE_RESERVE_M) || (r && rear.gap<CAR_TAPE_RESERVE_M))
        cl.caution=5U;
    if (cl.caution)
    {
        --cl.caution;
        const float cap=175.0f*(100.0f*RM_COUNT_M);
        if (next->command.target_vel>cap)
        {
            next->command.target_omega*=cap/next->command.target_vel;
            next->command.target_vel=cap;
            d->action|=CL_SLOW;
        }
    }
}
#endif
