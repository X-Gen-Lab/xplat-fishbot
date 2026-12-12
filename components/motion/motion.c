/**
 * \file            motion.c
 * \brief           Four-wheel kinematics and measured pose integration.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <math.h>

/** \brief           Reject non-finite planar values. */
static bool valid(fb_planar_t v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.yaw);
}

/** \brief           Return the effective rotation arm in metres. */
static double lever(const fb_geometry_t* g) {
    if (!isfinite(g->track_m) || g->track_m <= 0.0)
        return 0.0;
    if (g->type == FB_DIFFERENTIAL)
        return 0.5 * g->track_m;
    if (g->type != FB_MECANUM_X || !isfinite(g->wheelbase_m) ||
        g->wheelbase_m <= 0.0)
        return 0.0;
    return 0.5 * (g->track_m + g->wheelbase_m);
}

bool fb_motion_targets(const fb_geometry_t* g, fb_planar_t cmd,
                       uint64_t received_us, uint64_t now_us, uint64_t ttl_us,
                       double out[4]) {
    for (int i = 0; i < 4; ++i)
        out[i] = 0.0;
    const double k = lever(g);
    if (received_us > now_us || now_us - received_us >= ttl_us ||
        !isfinite(k) || k <= 0.0 || !valid(cmd) || !isfinite(g->max_mps) ||
        g->max_mps <= 0.0 || (g->type == FB_DIFFERENTIAL && cmd.y != 0.0))
        return false;

    const double turn = k * cmd.yaw;
    const double v[4] = {cmd.x - cmd.y - turn, cmd.x + cmd.y + turn,
                         cmd.x + cmd.y - turn, cmd.x - cmd.y + turn};
    double peak = g->max_mps;
    for (int i = 0; i < 4; ++i) {
        if (!isfinite(v[i]))
            return false;
        if (fabs(v[i]) > peak)
            peak = fabs(v[i]);
    }
    const double scale = g->max_mps / peak;
    for (int i = 0; i < 4; ++i)
        out[i] = v[i] * scale;
    return true;
}

bool fb_motion_observe(const fb_geometry_t* g, const int32_t delta[4],
                       uint32_t dt_us, double measured[4], fb_planar_t* twist,
                       fb_planar_t* pose) {
    const double k = lever(g);
    if (!isfinite(k) || k <= 0.0 || dt_us == 0 || !valid(*pose))
        return false;
    const double dt = dt_us * 1e-6;
    double w[4];
    for (int i = 0; i < 4; ++i) {
        const double m = g->meters_per_count[i];
        if (!isfinite(m) || m <= 0.0)
            return false;
        w[i] = delta[i] * m / dt;
        if (!isfinite(w[i]))
            return false;
    }
    const fb_planar_t v = {
        (w[0] + w[1] + w[2] + w[3]) / 4.0,
        g->type == FB_MECANUM_X ? (-w[0] + w[1] + w[2] - w[3]) / 4.0 : 0.0,
        (-w[0] + w[1] - w[2] + w[3]) / (4.0 * k)};
    if (!fb_motion_integrate(pose, v, dt_us))
        return false;
    for (int i = 0; i < 4; ++i)
        measured[i] = w[i];
    *twist = v;
    return true;
}

bool fb_plan_init(fb_planner_t* p, const fb_limits_t* l) {
    *p = (fb_planner_t){0};
    if (!(l->linear_mps > 0 && l->linear_mps <= 100 && l->yaw_radps > 0 &&
          l->yaw_radps <= 100 && l->accel_mps2 > 0 && l->accel_mps2 <= 100 &&
          l->decel_mps2 > 0 && l->decel_mps2 <= 100 && l->jerk_mps3 > 0 &&
          l->jerk_mps3 <= 20000))
        return false;
    const double interval = FB_PERIOD_US * 1e-6;
    double width = ceil(2 * fmax(l->accel_mps2, l->decel_mps2) /
                        (l->jerk_mps3 * interval));
    if (!(width >= 1 && width <= FB_SMOOTH_MAX))
        return false;
    p->width = (unsigned)width;
    return true;
}

bool fb_plan_step(fb_planner_t* p, const fb_geometry_t* g, const fb_limits_t* l,
                  fb_planar_t cmd, double target[4]) {
    double goal[4];
    for (unsigned i = 0; i < 4; ++i)
        target[i] = 0;
    if (!valid(cmd) || p->width > FB_SMOOTH_MAX || p->head >= p->width ||
        (g->type == FB_DIFFERENTIAL && cmd.y != 0))
        return false;
    double scale = fmax(1, fmax(hypot(cmd.x, cmd.y) / l->linear_mps,
                                fabs(cmd.yaw) / l->yaw_radps));
    fb_planar_t v = {cmd.x / scale, cmd.y / scale, cmd.yaw / scale};
    if (!isfinite(scale) || !fb_motion_targets(g, v, 0, 0, 1, goal))
        return false;

    /* One fraction for the entire segment preserves kinematic consistency. */
    double fraction = 1;
    for (unsigned i = 0; i < 4; ++i) {
        double delta = goal[i] - p->ramp[i];
        double rate = delta * p->ramp[i] < 0 ? l->decel_mps2 : l->accel_mps2;
        if (goal[i] * p->ramp[i] < 0)
            rate = fmin(rate, l->accel_mps2);
        if (delta)
            fraction =
                fmin(fraction, rate * (FB_PERIOD_US * 1e-6) / fabs(delta));
    }
    /* Positive weights keep speeds feasible. Re-sum for exact finite stops.
     * The jerk is (newest ramp rate - oldest rate) / window duration. */
    for (unsigned i = 0; i < 4; ++i) {
        p->ramp[i] = fraction == 1
                         ? goal[i]
                         : p->ramp[i] + fraction * (goal[i] - p->ramp[i]);
        p->history[p->head][i] = p->ramp[i];
        for (unsigned j = 0; j < p->width; ++j)
            target[i] += p->history[j][i];
        target[i] /= p->width;
    }
    p->head = (p->head + 1) % p->width;
    return true;
}

bool fb_motion_integrate(fb_planar_t* pose, fb_planar_t v, uint32_t dt_us) {
    double dt = dt_us * 1e-6;
    if (!valid(v) || !valid(*pose) || !dt_us)
        return false;
    const double da = v.yaw * dt;
    const double mid = pose->yaw + 0.5 * da;
    const double a = pose->yaw + da;
    if (!isfinite(mid) || !isfinite(a))
        return false;
    const fb_planar_t next = {pose->x + (v.x * cos(mid) - v.y * sin(mid)) * dt,
                              pose->y + (v.x * sin(mid) + v.y * cos(mid)) * dt,
                              atan2(sin(a), cos(a))};
    if (!valid(next))
        return false;
    *pose = next;
    return true;
}
