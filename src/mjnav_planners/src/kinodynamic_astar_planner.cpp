#include <mjnav_planners/kinodynamic_astar_planner.hpp>

namespace mjnav_planners
{

    void ObvpSolution2D::evaluate(double t,
                                  double &px, double &py,
                                  double &vx, double &vy,
                                  double &ax, double &ay) const noexcept
    {
        const double t_squ = (1.0 / 2.0) * t * t;
        const double t_tri = (1.0 / 3.0) * t_squ * t;
        ax = alpha_x * t + beta_x;
        ay = alpha_y * t + beta_y;
        vx = alpha_x * t_squ + beta_x * t + vx0;
        vy = alpha_y * t_squ + beta_y * t + vy0;
        px = alpha_x * t_tri + beta_x * t_squ + vx0 * t + px0;
        py = alpha_y * t_tri + beta_y * t_squ + vy0 * t + py0;
    }

    int solveDepressedQuarticPositive(double p,
                                      double q,
                                      double r,
                                      std::array<double, 4> &out_roots) noexcept
    {
        int count = 0;
        auto addPolishedRoot = [&](double t) noexcept
        {
            if (!(t > 1e-9) || !std::isfinite(t))
            {
                return;
            }
            // 2 步牛顿法抛光至机器精度 1e-15
            for (int iter = 0; iter < 2; ++iter)
            {
                const double f = ((t * t + p) * t + q) * t + r;
                const double df = (4.0 * t * t + 2.0 * p) * t + q;
                if (std::abs(df) > 1e-12)
                {
                    const double t_next = t - f / df;
                    if (t_next > 1e-9)
                    {
                        t = t_next;
                    }
                }
            }
            out_roots[static_cast<std::size_t>(count++)] = t;
        };

        // q ≈ 0 时退化为关于 u = T^2 的一元二次方程 u^2 + p*u + r = 0
        if (std::abs(q) <= 1e-12 * (1.0 + std::abs(p) + std::abs(r)))
        {
            const double disc = p * p - 4.0 * r;
            if (disc >= 0.0)
            {
                const double sd = std::sqrt(disc);
                const double u1 = 0.5 * (-p + sd);
                const double u2 = 0.5 * (-p - sd);
                if (u1 > 1e-18)
                {
                    addPolishedRoot(std::sqrt(u1));
                }
                if (u2 > 1e-18 && std::abs(u2 - u1) > 1e-15)
                {
                    addPolishedRoot(std::sqrt(u2));
                }
            }
            return count;
        }

        // 费拉里配方法三次预解方程: y^3 - 0.5*p*y^2 - r*y + (0.5*p*r - 0.125*q^2) = 0
        const double a2 = -0.5 * p;
        const double a1 = -r;
        const double a0 = 0.5 * p * r - 0.125 * q * q;
        const double Q = (3.0 * a1 - a2 * a2) / 9.0;
        const double R = (9.0 * a2 * a1 - 27.0 * a0 - 2.0 * a2 * a2 * a2) / 54.0;
        const double D = Q * Q * Q + R * R;

        double y = 0.0;
        if (D >= 0.0)
        {
            const double sd = std::sqrt(D);
            y = std::cbrt(R + sd) + std::cbrt(R - sd) - a2 / 3.0;
        }
        else
        {
            const double theta = std::acos(std::clamp(R / std::sqrt(-Q * Q * Q), -1.0, 1.0));
            const double m = 2.0 * std::sqrt(-Q);
            y = m * std::cos(theta / 3.0) - a2 / 3.0;
            for (int k = 1; k < 3; ++k)
            {
                const double yk =
                    m * std::cos((theta + 2.0 * M_PI * static_cast<double>(k)) / 3.0) - a2 / 3.0;
                if (2.0 * yk - p > 2.0 * y - p)
                {
                    y = yk;
                }
            }
        }

        const double w2 = 2.0 * y - p;
        if (w2 <= 1e-18)
        {
            return 0;
        }
        const double w = std::sqrt(w2);

        for (double sgn : {1.0, -1.0})
        {
            const double b = -sgn * w;
            const double c = y + sgn * (q / (2.0 * w));
            const double disc = b * b - 4.0 * c;
            if (disc >= -1e-12)
            {
                const double sd = std::sqrt(std::max(0.0, disc));
                addPolishedRoot(0.5 * (-b + sd));
                if (sd > 1e-12)
                {
                    addPolishedRoot(0.5 * (-b - sd));
                }
            }
        }
        return count;
    }
    ObvpSolution2D solveObvp2D(double px0, double py0,
                               double vx0, double vy0,
                               double pxf, double pyf,
                               double vxf, double vyf,
                               double time_weight_rho) noexcept
    {

        ObvpSolution2D sol;
        const double delta_px = pxf - px0;
        const double delta_py = pyf - py0;

        const double vx_sum = vx0 + vxf;
        const double vy_sum = vy0 + vyf;

        double c1 = 4 * (vx_sum * vx_sum + vy_sum * vy_sum - vx0 * vxf - vy0 * vyf);
        double c2 = -12 * (delta_px * vx_sum + delta_py * vy_sum);
        double c3 = 12 * (delta_px * delta_px + delta_py * delta_py);

        std::array<double, 4> out_roots{};
        const int num_roots = solveDepressedQuarticPositive(-c1 / time_weight_rho, -2. * c2 / time_weight_rho, -3 * c3 / time_weight_rho, out_roots);

        double min_J = std::numeric_limits<double>::infinity();
        int best_idx = -1;

        double inv_t, inv_t_squ, inv_t_tri;

        for (int i = 0; i < num_roots; i++)
        {
            const double root = out_roots[i];
            if (root > 0)
            {
                double tinv_t = 1. / root;
                double tinv_t_squ = inv_t * inv_t;
                double tinv_t_tri = inv_t_squ * inv_t;
                double J = time_weight_rho * root + c1 * tinv_t + c2 * tinv_t_squ + c3 * tinv_t_tri;
                if (J < min_J)
                {
                    best_idx = i;
                    min_J = J;
                    inv_t = tinv_t;
                    inv_t_squ = tinv_t_squ;
                    inv_t_tri = tinv_t_tri;
                }
            }
        }
        if (best_idx == -1)

        {
            return sol;
        }
        const double T = out_roots[best_idx];

        double delta_px_free = delta_px - vx0 * T;
        double delta_py_free = delta_py - vy0 * T;

        double delta_vx = vxf - vx0;
        double delta_vy = vyf - vy0;

        sol.alpha_x = (-12 * delta_px_free + 6 * T * delta_vx) * inv_t_tri;
        sol.alpha_y = (-12 * delta_py_free + 6 * T * delta_vy) * inv_t_tri;

        sol.beta_x = (6 * delta_px_free - 2 * T * delta_vx) * inv_t_squ;
        sol.beta_y = (6 * delta_py_free - 2 * T * delta_vy) * inv_t_squ;
        sol.valid = true;
        sol.optimal_time = T;
        sol.optimal_cost = min_J;

        sol.px0 = px0;
        sol.py0 = py0;
        sol.vx0 = vx0;
        sol.vy0 = vy0;
        return sol;
    }
}