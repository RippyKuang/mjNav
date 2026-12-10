#include <mjnav_planners/dubins_rs_curve.hpp>
#include <cmath>

namespace mjnav_planners
{

    CurvePath makeCurvePath(const std::array<CurveSegType, 5> &raw_types,
                            const std::array<double, 5> &raw_lengths_unit,
                            double turning_radius_m,
                            const CurveCostWeights &weights) noexcept
    {
        CurvePath path;
        path.turning_radius_m = turning_radius_m;
        path.total_length_m = 0;
        path.cost = 0;

        double last_length = 0;
        for (std::size_t i = 0; i < CurvePath::kMaxSegs; i++)
        {
            const double abs_len = std::abs(raw_lengths_unit[i]);
            if (abs_len > CurvePath::kEpsLen)
            {
                path.types[i] = raw_types[i];
                path.lengths_unit[i] = raw_lengths_unit[i];
                if (raw_lengths_unit[i] * last_length < 0)
                    path.num_cusps++;
                path.num_segs++;
                path.total_length_m += abs_len * turning_radius_m;

                double weight_reverse = raw_lengths_unit[i] < 0 ? weights.reverse_penalty : 0;
                double weight_steer = ( path.types[i] != CurveSegType::kStraight)? weights.steer_penalty : 1.0;
                path.cost += weight_reverse * weight_steer * abs_len;
                last_length = raw_lengths_unit[i];
            }
        }
        if (path.num_segs == 0)
        {
            path.types[0] = CurveSegType::kStraight;
            path.num_segs = 1;

            return path;
        }

        path.cost += path.num_cusps * weights.gear_switch_penalty;

        return path;
    }

}