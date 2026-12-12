/**
 * \file            planner.c
 * \brief           Check the trajectory envelope under arbitrary retargeting.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/** \brief           Repeat a deterministic stream of signed inputs. */
static double random_value(uint32_t* seed) {
    *seed = *seed * 1664525u + 1013904223u;
    return (double)*seed / UINT32_MAX - .5;
}

/** \brief           Test angular, linear, acceleration and jerk constraints. */
static void properties(fb_chassis_type_t type) {
    fb_geometry_t g = {type, .36, .216, .18, {.001, .001, .001, .001}};
    fb_limits_t l = {.11, .4, .8, .8, 8};
    fb_planner_t p;
    assert(fb_plan_init(&p, &l));
    double prior[4] = {0}, acceleration[4] = {0}, w[4];
    uint32_t seed = 3759;
    fb_planar_t cmd = {.5, 0, .8};
    for (unsigned n = 0; n < 20100; ++n) {
        if (n > 100 && n % 11 == 0) {
            cmd.x = random_value(&seed);
            cmd.y = type == FB_MECANUM_X ? random_value(&seed) : 0;
            cmd.yaw = 4 * random_value(&seed);
        }
        if (n >= 20000)
            cmd = (fb_planar_t){0};
        assert(fb_plan_step(&p, &g, &l, cmd, w));
        double x = (w[0] + w[1] + w[2] + w[3]) / 4;
        double y = (-w[0] + w[1] + w[2] - w[3]) / 4;
        double arm = .18 + (type == FB_MECANUM_X ? .108 : 0);
        double yaw = (-w[0] + w[1] - w[2] + w[3]) / (4 * arm);
        assert(hypot(x, y) <= l.linear_mps + 1e-10);
        assert(fabs(yaw) <= l.yaw_radps + 1e-10);
        if (n < 100)
            assert(fabs(.5 * yaw - .8 * x) <= 1e-10 && x > 0);
        for (int i = 0; i < 4; ++i) {
            double a = (w[i] - prior[i]) * 100;
            assert(fabs(w[i]) <= .18 + 1e-10);
            assert(fabs(a) <= .8 + 1e-9);
            assert(fabs(a - acceleration[i]) * 100 <= 8 + 1e-8);
            prior[i] = w[i];
            acceleration[i] = a;
        }
    }
    for (int i = 0; i < 4; ++i)
        assert(w[i] == 0);
    assert(!fb_plan_step(&p, &g, &l, (fb_planar_t){NAN, 0, 0}, w));
    l.jerk_mps3 = .1;
    assert(!fb_plan_init(&p, &l));
}

/** \brief           A fast brake cannot leak through a filtered zero crossing.
 */
static void reversal(void) {
    fb_geometry_t g = {
        FB_DIFFERENTIAL, .36, .216, .18, {.001, .001, .001, .001}};
    for (int test = 0; test < 2; ++test) {
        fb_limits_t l = {.18, 1, test ? .4 : 1.2, test ? 1.2 : .4, 8};
        fb_planner_t p;
        assert(fb_plan_init(&p, &l));
        double v = 0, w[4];
        for (int n = 0; n < 170; ++n) {
            fb_planar_t target = {n < 65 ? -.12 : n < 75 ? 0 : .12, 0, 0};
            assert(fb_plan_step(&p, &g, &l, target, w));
            double a = (w[0] - v) * 100;
            double bound = v * a < 0 ? l.decel_mps2 : l.accel_mps2;
            assert(fabs(a) <= bound + 1e-9);
            v = w[0];
        }
        assert(fabs(v - .12) < 1e-9);
    }
}

/** \brief           Verify both physical wheel layouts. */
int main(void) {
    reversal();
    properties(FB_DIFFERENTIAL);
    properties(FB_MECANUM_X);
    puts("PASS 40200 synchronized trajectory steps and finite stop");
    return 0;
}
