/**
 * \file            motion.c
 * \brief           Four-wheel kinematics and measured pose integration.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <float.h>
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
    if (!(k > 0.0 && k <= DBL_MAX / 4) || dt_us == 0 || !valid(*pose))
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

static bool valid_limits(const fb_limits_t* l) {
    return l->linear_mps > 0 && l->linear_mps <= 100 && l->yaw_radps > 0 &&
           l->yaw_radps <= 100 && l->accel_mps2 > 0 && l->accel_mps2 <= 100 &&
           l->decel_mps2 > 0 && l->decel_mps2 <= 100 && l->jerk_mps3 > 0 &&
           l->jerk_mps3 <= 20000;
}

bool fb_plan_init(fb_planner_t* p, const fb_limits_t* l) {
    *p = (fb_planner_t){0};
    if (!valid_limits(l))
        return false;
    /* Compare 200*a <= N*J. Preserve exact decimal boundaries on the
     * profile's 10^-12 SI grid when both values round trip, otherwise
     * compare the binary64 products including their rounding residuals. */
    const double a = fmin(l->accel_mps2, l->decel_mps2);
    const double j = l->jerk_mps3;
    const double ai = round(a * 1e12), ji = round(j * 1e12);
    bool grid = ai / 1e12 == a && ji / 1e12 == j;
    const unsigned factor = 2000000 / FB_PERIOD_US;
    unsigned width = 1;
    for (; width <= FB_SMOOTH_MAX; ++width) {
        if (grid) {
            if ((uint64_t)ai * factor <= (uint64_t)ji * width)
                break;
        } else {
            double left = a * factor, right = j * width;
            if (left < right || (left == right && fma(a, factor, -left) <=
                                                      fma(j, width, -right)))
                break;
        }
    }
    if (width > FB_SMOOTH_MAX)
        return false;
    p->width = width;
    return true;
}

/** \brief           Half of the command word's quantization interval. */
static double uncertainty(double x) {
    if (!x || fabs(x) > FLT_MAX || (double)(float)x != x)
        return 0;
    int exponent;
    frexp(x, &exponent);
    return ldexp(1., (exponent < FLT_MIN_EXP ? FLT_MIN_EXP : exponent) -
                         FLT_MANT_DIG - 1);
}

bool fb_plan_step(fb_planner_t* p, const fb_geometry_t* g, const fb_limits_t* l,
                  fb_planar_t cmd, double target[4]) {
    double goal[4];
    for (unsigned i = 0; i < 4; ++i)
        target[i] = 0;
    if (!valid(cmd) || !valid_limits(l) || p->width > FB_SMOOTH_MAX ||
        p->head >= p->width || (g->type == FB_DIFFERENTIAL && cmd.y != 0))
        return false;
    double scale = fmax(1, fmax(hypot(cmd.x, cmd.y) / l->linear_mps,
                                fabs(cmd.yaw) / l->yaw_radps));
    fb_planar_t v = {cmd.x / scale, cmd.y / scale, cmd.yaw / scale};
    if (!isfinite(scale) || !fb_motion_targets(g, v, 0, 0, 1, goal))
        return false;

    /* Bound cancellation in m/s before wheel saturation. Account for
     * quantization only for an entire binary32 velocity tuple. A lone
     * tiny command cannot cancel another term. */
    double k = lever(g);
    double total = fabs(v.x) + fabs(v.y) + fabs(k * v.yaw);
    double bound = 4 * DBL_EPSILON * total;
    if (fabs(cmd.x) <= FLT_MAX && fabs(cmd.y) <= FLT_MAX &&
        fabs(cmd.yaw) <= FLT_MAX && (double)(float)cmd.x == cmd.x &&
        (double)(float)cmd.y == cmd.y && (double)(float)cmd.yaw == cmd.yaw)
        bound += (uncertainty(cmd.x) + uncertainty(cmd.y) +
                  k * uncertainty(cmd.yaw)) /
                 scale;
    double peak = fmax(fabs(v.x - v.y) + fabs(k * v.yaw),
                       fabs(v.x + v.y) + fabs(k * v.yaw));
    bound *= g->max_mps / fmax(peak, g->max_mps);
    for (unsigned i = 0; i < 4; ++i)
        if (fabs(goal[i]) < peak && fabs(goal[i]) <= bound)
            goal[i] = 0;

    /* One fraction for the entire segment preserves kinematic consistency. */
    double fraction = 1;
    for (unsigned i = 0; i < 4; ++i) {
        double delta = goal[i] - p->ramp[i];
        if (!isfinite(delta))
            return false;
        /* A reversal can occur inside any future smoothing window. */
        double rate = fmin(l->accel_mps2, l->decel_mps2);
        if (delta)
            fraction =
                fmin(fraction, rate * (FB_PERIOD_US * 1e-6) / fabs(delta));
    }
    /* Positive weights keep speeds feasible. Re-sum for exact finite stops.
     * The jerk is (newest ramp rate - oldest rate) / window duration. */
    double ramp[4], sum[4] = {0};
    for (unsigned i = 0; i < 4; ++i) {
        ramp[i] = fraction == 1
                      ? goal[i]
                      : p->ramp[i] + fraction * (goal[i] - p->ramp[i]);
        for (unsigned j = 0; j < p->width; ++j)
            sum[i] += j == p->head ? ramp[i] : p->history[j][i];
        if (!isfinite(sum[i]))
            return false;
    }
    for (unsigned i = 0; i < 4; ++i) {
        p->ramp[i] = p->history[p->head][i] = ramp[i];
        target[i] = sum[i] / p->width;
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
