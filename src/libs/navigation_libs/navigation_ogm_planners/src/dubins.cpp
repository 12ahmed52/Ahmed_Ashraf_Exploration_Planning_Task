#include "navigation_ogm_planners/dubins.hpp"

DubinsPath::DubinsPath(double turning_radius) : m_minimum_turning_radius(turning_radius) {}

double DubinsPath::Distance(double x1, double y1, double theta1, double x2, double y2,
                            double theta2)
{
    double q0[] = {x1, y1, theta1};
    double q1[] = {x2, y2, theta2};
    Dubins path;
    dubins_shortest_path(path, q0, q1, m_minimum_turning_radius);
    return dubins_path_length(path);
}

int DubinsPath::dubins_shortest_path(Dubins &path, double q0[3], double q1[3], double rho)
{
    int i, errcode;
    DubinsIntermediateResults in;
    double params[3];
    double cost;
    double best_cost = INFINITY;
    int best_word = -1;
    errcode = dubins_intermediate_results(in, q0, q1, rho);
    if (errcode != static_cast<int>(ErrorCode::EDUBOK))
    {
        return errcode;
    }

    path.qi[0] = q0[0];
    path.qi[1] = q0[1];
    path.qi[2] = q0[2];
    path.rho = rho;

    for (i = 0; i < 6; i++)
    {
        DubinsPathType pathType = (DubinsPathType) i;
        errcode = dubins_word(in, pathType, params);
        if (errcode == static_cast<int>(ErrorCode::EDUBOK))
        {
            cost = params[0] + params[1] + params[2];
            if (cost < best_cost)
            {
                best_word = i;
                best_cost = cost;
                path.param[0] = params[0];
                path.param[1] = params[1];
                path.param[2] = params[2];
                path.type = pathType;
            }
        }
    }
    if (best_word == -1)
    {
        return static_cast<int>(ErrorCode::EDUBNOPATH);
    }
    return static_cast<int>(ErrorCode::EDUBOK);
}

int DubinsPath::dubins_word(DubinsIntermediateResults &in, DubinsPathType pathType, double out[3])
{
    int result;
    switch (pathType)
    {
        case DubinsPathType::LSL:
            result = dubins_LSL(in, out);
            break;
        case DubinsPathType::RSL:
            result = dubins_RSL(in, out);
            break;
        case DubinsPathType::LSR:
            result = dubins_LSR(in, out);
            break;
        case DubinsPathType::RSR:
            result = dubins_RSR(in, out);
            break;
        case DubinsPathType::LRL:
            result = dubins_LRL(in, out);
            break;
        case DubinsPathType::RLR:
            result = dubins_RLR(in, out);
            break;
        default:
            result = static_cast<int>(ErrorCode::EDUBNOPATH);
    }
    return result;
}

int DubinsPath::dubins_intermediate_results(DubinsIntermediateResults &in, double q0[3],
                                            double q1[3], double rho)
{
    double dx, dy, D, d, theta, alpha, beta;
    if (rho <= 0.0)
    {
        return static_cast<int>(ErrorCode::EDUBBADRHO);
    }

    dx = q1[0] - q0[0];
    dy = q1[1] - q0[1];
    D = sqrt(dx * dx + dy * dy);
    d = D / rho;
    theta = 0;

    /* test required to prevent domain errors if dx=0 and dy=0 */
    if (d > 0)
    {
        theta = mod2pi(atan2(dy, dx));
    }
    alpha = mod2pi(q0[2] - theta);
    beta = mod2pi(q1[2] - theta);

    in.alpha = alpha;
    in.beta = beta;
    in.d = d;
    in.sa = sin(alpha);
    in.sb = sin(beta);
    in.ca = cos(alpha);
    in.cb = cos(beta);
    in.c_ab = cos(alpha - beta);
    in.d_sq = d * d;

    return static_cast<int>(ErrorCode::EDUBOK);
}

double DubinsPath::fmodr(double x, double y)
{
    return x - y * floor(x / y);
}

double DubinsPath::mod2pi(double theta)
{
    return fmodr(theta, 2 * M_PI);
}

int DubinsPath::dubins_LSL(DubinsIntermediateResults &in, double out[3])
{
    double tmp0, tmp1, p_sq;

    tmp0 = in.d + in.sa - in.sb;
    p_sq = 2 + in.d_sq - (2 * in.c_ab) + (2 * in.d * (in.sa - in.sb));

    if (p_sq >= 0)
    {
        tmp1 = atan2((in.cb - in.ca), tmp0);
        out[0] = mod2pi(tmp1 - in.alpha);
        out[1] = sqrt(p_sq);
        out[2] = mod2pi(in.beta - tmp1);
        return static_cast<int>(ErrorCode::EDUBOK);
    }
    return static_cast<int>(ErrorCode::EDUBNOPATH);
}

int DubinsPath::dubins_RSR(DubinsIntermediateResults &in, double out[3])
{
    double tmp0 = in.d - in.sa + in.sb;
    double p_sq = 2 + in.d_sq - (2 * in.c_ab) + (2 * in.d * (in.sb - in.sa));
    if (p_sq >= 0)
    {
        double tmp1 = atan2((in.ca - in.cb), tmp0);
        out[0] = mod2pi(in.alpha - tmp1);
        out[1] = sqrt(p_sq);
        out[2] = mod2pi(tmp1 - in.beta);
        return static_cast<int>(ErrorCode::EDUBOK);
    }
    return static_cast<int>(ErrorCode::EDUBNOPATH);
}

int DubinsPath::dubins_LSR(DubinsIntermediateResults &in, double out[3])
{
    double p_sq = -2 + (in.d_sq) + (2 * in.c_ab) + (2 * in.d * (in.sa + in.sb));
    if (p_sq >= 0)
    {
        double p = sqrt(p_sq);
        double tmp0 = atan2((-in.ca - in.cb), (in.d + in.sa + in.sb)) - atan2(-2.0, p);
        out[0] = mod2pi(tmp0 - in.alpha);
        out[1] = p;
        out[2] = mod2pi(tmp0 - mod2pi(in.beta));
        return static_cast<int>(ErrorCode::EDUBOK);
    }
    return static_cast<int>(ErrorCode::EDUBNOPATH);
}

int DubinsPath::dubins_RSL(DubinsIntermediateResults &in, double out[3])
{
    double p_sq = -2 + in.d_sq + (2 * in.c_ab) - (2 * in.d * (in.sa + in.sb));
    if (p_sq >= 0)
    {
        double p = sqrt(p_sq);
        double tmp0 = atan2((in.ca + in.cb), (in.d - in.sa - in.sb)) - atan2(2.0, p);
        out[0] = mod2pi(in.alpha - tmp0);
        out[1] = p;
        out[2] = mod2pi(in.beta - tmp0);
        return static_cast<int>(ErrorCode::EDUBOK);
    }
    return static_cast<int>(ErrorCode::EDUBNOPATH);
}

int DubinsPath::dubins_RLR(DubinsIntermediateResults &in, double out[3])
{
    double tmp0 = (6. - in.d_sq + 2 * in.c_ab + 2 * in.d * (in.sa - in.sb)) / 8.;
    double phi = atan2(in.ca - in.cb, in.d - in.sa + in.sb);
    if (fabs(tmp0) <= 1)
    {
        double p = mod2pi((2 * M_PI) - acos(tmp0));
        double t = mod2pi(in.alpha - phi + mod2pi(p / 2.));
        out[0] = t;
        out[1] = p;
        out[2] = mod2pi(in.alpha - in.beta - t + mod2pi(p));
        return static_cast<int>(ErrorCode::EDUBOK);
    }
    return static_cast<int>(ErrorCode::EDUBNOPATH);
}

int DubinsPath::dubins_LRL(DubinsIntermediateResults &in, double out[3])
{
    double tmp0 = (6. - in.d_sq + 2 * in.c_ab + 2 * in.d * (in.sb - in.sa)) / 8.;
    double phi = atan2(in.ca - in.cb, in.d + in.sa - in.sb);
    if (fabs(tmp0) <= 1)
    {
        double p = mod2pi(2 * M_PI - acos(tmp0));
        double t = mod2pi(-in.alpha - phi + p / 2.);
        out[0] = t;
        out[1] = p;
        out[2] = mod2pi(mod2pi(in.beta) - in.alpha - t + mod2pi(p));
        return static_cast<int>(ErrorCode::EDUBOK);
    }
    return static_cast<int>(ErrorCode::EDUBNOPATH);
}

double DubinsPath::dubins_path_length(Dubins &path)
{
    double length = 0.;
    length += path.param[0];
    length += path.param[1];
    length += path.param[2];
    length = length * path.rho;
    return length;
}

VectorVec3d DubinsPath::GetDCPath(const Vec3d &start_state, const Vec3d &goal_state,
                                  const double step_size, double &length)
{
    VectorVec3d sampled_path;
    double q0[] = {start_state[0], start_state[1], start_state[2]};
    double q1[] = {goal_state[0], goal_state[1], goal_state[2]};
    Dubins path;

    dubins_shortest_path(path, q0, q1, m_minimum_turning_radius);
    length = dubins_path_length(path);
    dubins_path_sample_many(path, step_size, length, sampled_path);
    return sampled_path;
}

int DubinsPath::dubins_path_sample_many(Dubins &path, double stepSize, double length,
                                        VectorVec3d &sampled_path)
{
    int retcode;
    double q[3];
    double x = 0.0;
    while (x < length)
    {
        dubins_path_sample(path, x, q, length);
        sampled_path.emplace_back(q[0], q[1], q[2]);
        x += stepSize;
    }
    return 0;
}

int DubinsPath::dubins_path_sample(Dubins &path, double t, double q[3], double length)
{
    double tprime = t / path.rho;
    double qi[3];
    double q1[3];
    double q2[3];
    const auto &types = DIRDATA[static_cast<int>(path.type)];
    double p1, p2;

    if (t < 0 || t > length)
    {
        return static_cast<int>(ErrorCode::EDUBPARAM);
    }

    qi[0] = 0.0;
    qi[1] = 0.0;
    qi[2] = path.qi[2];

    p1 = path.param[0];
    p2 = path.param[1];
    dubins_segment(p1, qi, q1, types[0]);
    dubins_segment(p2, q1, q2, types[1]);
    if (tprime < p1)
    {
        dubins_segment(tprime, qi, q, types[0]);
    }
    else if (tprime < (p1 + p2))
    {
        dubins_segment(tprime - p1, q1, q, types[1]);
    }
    else
    {
        dubins_segment(tprime - p1 - p2, q2, q, types[2]);
    }

    q[0] = q[0] * path.rho + path.qi[0];
    q[1] = q[1] * path.rho + path.qi[1];
    q[2] = mod2pi(q[2]);

    return static_cast<int>(ErrorCode::EDUBOK);
}

void DubinsPath::dubins_segment(double t, double qi[3], double qt[3], SegmentType type)
{
    double st = sin(qi[2]);
    double ct = cos(qi[2]);
    if (type == SegmentType::L_SEG)
    {
        qt[0] = +sin(qi[2] + t) - st;
        qt[1] = -cos(qi[2] + t) + ct;
        qt[2] = t;
    }
    else if (type == SegmentType::R_SEG)
    {
        qt[0] = -sin(qi[2] - t) + st;
        qt[1] = +cos(qi[2] - t) - ct;
        qt[2] = -t;
    }
    else if (type == SegmentType::S_SEG)
    {
        qt[0] = ct * t;
        qt[1] = st * t;
        qt[2] = 0.0;
    }
    qt[0] += qi[0];
    qt[1] += qi[1];
    qt[2] += qi[2];
}
