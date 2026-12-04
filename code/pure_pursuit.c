#include "pure_pursuit.h"
#include <math.h>

#define PP_MIN_DISTANCE_SQ (1e-6f)

static float distance_sq(ipm_ground_point_t point)
{
    return point.x * point.x + point.y * point.y;
}

static int usable_point(ipm_ground_point_t point)
{
    float dist_sq = distance_sq(point);
    return point.x > 0.0f && isfinite(dist_sq) && dist_sq >= PP_MIN_DISTANCE_SQ;
}

static int valid_config(const pure_pursuit_config_t *config)
{
    return config != NULL && config->lookahead_m > 0.0f &&
        isfinite(config->lookahead_m * config->lookahead_m) &&
        config->lookahead_m * config->lookahead_m >= PP_MIN_DISTANCE_SQ &&
        isfinite(config->cruise_speed_mps) && config->cruise_speed_mps > 0.0f &&
        isfinite(config->junction_speed_mps) && config->junction_speed_mps > 0.0f &&
        config->junction_speed_mps <= config->cruise_speed_mps &&
        isfinite(config->max_omega_radps) && config->max_omega_radps > 0.0f &&
        config->junction_clear_frames > 0U;
}

static uint8_t junction_exits(const pure_pursuit_junction_t *junction)
{
    uint8_t mask = 0U;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT) && usable_point(junction->straight))
        mask |= PURE_PURSUIT_EXIT_STRAIGHT;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_LEFT) && usable_point(junction->left))
        mask |= PURE_PURSUIT_EXIT_LEFT;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_RIGHT) && usable_point(junction->right))
        mask |= PURE_PURSUIT_EXIT_RIGHT;
    return mask;
}

/* Intersect a segment from inside the lookahead circle to its outside. */
static ipm_ground_point_t circle_crossing(ipm_ground_point_t a,
    ipm_ground_point_t b, float radius_sq)
{
    float dx = b.x - a.x;
    float dy = b.y - a.y;
    float aa = dx * dx + dy * dy;
    float ab = a.x * dx + a.y * dy;
    float gap = radius_sq - distance_sq(a);
    if (aa > 0.0f)
    {
        float root = sqrtf(ab * ab + aa * gap);
        /* Equivalent forms avoid subtracting nearly equal numbers. */
        float t = ab > 0.0f ? gap / (root + ab) : (root - ab) / aa;
        t = fminf(1.0f, fmaxf(0.0f, t));
        b.x = a.x + t * dx;
        b.y = a.y + t * dy;
    }
    return b;
}

/* Use the last visible point if the path stops short of the lookahead circle. */
static int find_target(const ipm_ground_point_t *path, size_t count,
    const ipm_ground_point_t *exit, float radius_sq, ipm_ground_point_t *out)
{
    size_t i;
    int found = 0;
    int adjacent = 0;
    ipm_ground_point_t previous = {0.0f, 0.0f};

    for (i = 0; i < count || (i == count && exit != NULL); ++i)
    {
        ipm_ground_point_t point = (i == count) ? *exit : path[i];
        if (!usable_point(point))
        {
            adjacent = 0;
            continue;
        }
        found = 1;
        if (distance_sq(point) >= radius_sq)
        {
            *out = adjacent ? circle_crossing(previous, point, radius_sq) : point;
            return 1;
        }
        previous = point;
        adjacent = 1;
    }
    if (found) *out = previous;
    return found;
}

pure_pursuit_status_t pure_pursuit_update(pure_pursuit_state_t *state,
    const pure_pursuit_config_t *config, const ipm_ground_point_t *path,
    size_t count, const pure_pursuit_junction_t *junction,
    pure_pursuit_command_t *command)
{
    const ipm_ground_point_t *exit = NULL;
    ipm_ground_point_t target;
    float radius_sq;
    float target_dist_sq;
    float curvature;
    float speed;

    if (command == NULL) return PURE_PURSUIT_STOP;
    *command = (pure_pursuit_command_t){0};
    if (state == NULL || !valid_config(config) || (path == NULL && count != 0U))
        return PURE_PURSUIT_STOP;

    if (junction != NULL && junction->detected)
    {
        uint8_t mask = junction_exits(junction);
        state->clear_frames = 0U;
        if (state->locked_exit == 0U)
        {
            if (mask & PURE_PURSUIT_EXIT_STRAIGHT)
                state->locked_exit = PURE_PURSUIT_EXIT_STRAIGHT;
            else if (mask & PURE_PURSUIT_EXIT_LEFT)
                state->locked_exit = PURE_PURSUIT_EXIT_LEFT;
            else if (mask & PURE_PURSUIT_EXIT_RIGHT)
                state->locked_exit = PURE_PURSUIT_EXIT_RIGHT;
        }
        if (!(mask & state->locked_exit)) return PURE_PURSUIT_STOP;

        if (state->locked_exit == PURE_PURSUIT_EXIT_STRAIGHT) exit = &junction->straight;
        else if (state->locked_exit == PURE_PURSUIT_EXIT_LEFT) exit = &junction->left;
        else exit = &junction->right;
    }

    radius_sq = config->lookahead_m * config->lookahead_m;
    if (!find_target(path, count, exit, radius_sq, &target))
    {
        state->clear_frames = 0U;
        return PURE_PURSUIT_STOP;
    }
    if (!usable_point(target))
    {
        state->clear_frames = 0U;
        return PURE_PURSUIT_STOP;
    }
    if (exit == NULL && state->locked_exit != 0U)
    {
        /* Absence alone is not enough: require fresh, trackable frames. */
        if (++state->clear_frames < config->junction_clear_frames)
            return PURE_PURSUIT_STOP;
        state->locked_exit = 0U;
        state->clear_frames = 0U;
    }

    target_dist_sq = distance_sq(target);

    /* IPM uses x forward and y left: kappa = 2*y / (x*x + y*y). */
    curvature = 2.0f * target.y / target_dist_sq;
    speed = exit != NULL ? config->junction_speed_mps : config->cruise_speed_mps;
    if (target_dist_sq < radius_sq) speed *= sqrtf(target_dist_sq / radius_sq);
    if (curvature != 0.0f) speed = fminf(speed, config->max_omega_radps / fabsf(curvature));
    command->target_vel = speed;
    command->target_omega = speed * curvature;
    return exit != NULL ? PURE_PURSUIT_JUNCTION : PURE_PURSUIT_TRACK;
}