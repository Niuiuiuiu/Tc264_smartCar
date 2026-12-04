#ifndef PURE_PURSUIT_H_INCLUDED
#define PURE_PURSUIT_H_INCLUDED

#include <stddef.h>
#include <stdint.h>
#include "ipm.h"

enum
{
    PURE_PURSUIT_EXIT_LEFT = 1U << 0,
    PURE_PURSUIT_EXIT_STRAIGHT = 1U << 1,
    PURE_PURSUIT_EXIT_RIGHT = 1U << 2
};

typedef struct
{
    float lookahead_m;
    float cruise_speed_mps;
    float junction_speed_mps;
    float max_omega_radps;
    uint8_t junction_clear_frames;
} pure_pursuit_config_t;

typedef struct
{
    uint8_t locked_exit;
    uint8_t clear_frames;
} pure_pursuit_state_t;

typedef struct
{
    uint8_t detected;           /* Kept even if IPM rejects all exits. */
    uint8_t exit_mask;          /* Only exits with valid ground coordinates. */
    ipm_ground_point_t left;
    ipm_ground_point_t straight;
    ipm_ground_point_t right;
} pure_pursuit_junction_t;

typedef struct
{
    float target_vel;           /* m/s, forward positive */
    float target_omega;         /* rad/s, left positive */
} pure_pursuit_command_t;

typedef enum
{
    PURE_PURSUIT_STOP = 0,
    PURE_PURSUIT_TRACK,
    PURE_PURSUIT_JUNCTION
} pure_pursuit_status_t;

/* Zero-initialize state before the first call. Call once per fresh frame.
 * path is ordered near-to-far; at a junction it ends at the junction center.
 * A NULL junction means no junction was detected in the current frame.
 * STOP always writes zero velocity and omega when command is non-NULL. */
pure_pursuit_status_t pure_pursuit_update(pure_pursuit_state_t *state,
    const pure_pursuit_config_t *config, const ipm_ground_point_t *path,
    size_t count, const pure_pursuit_junction_t *junction,
    pure_pursuit_command_t *command);

#endif