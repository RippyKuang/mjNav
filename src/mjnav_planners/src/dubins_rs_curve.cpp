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
        uint8_t curr_seg = 0;
        for (std::size_t i = 0; i < CurvePath::kMaxSegs; i++)
        {
            if (raw_types[i] == CurveSegType::kNone)
                continue;

            const CurveSegType type = raw_types[i];
            const double raw_len_unit = raw_lengths_unit[i];
            const double abs_len_unit = std::abs(raw_lengths_unit[i]);

            if (abs_len_unit > CurvePath::kEpsLen)
            {
                path.types[curr_seg] = type;
                path.lengths_unit[curr_seg] = raw_len_unit;
                path.num_segs = curr_seg++;
                if (curr_seg > 0 && std::signbit(raw_len_unit) != std::signbit(last_length))
                    path.num_cusps++;
                path.total_length_m += abs_len_unit;

                double weight_reverse = raw_len_unit < 0 ? weights.reverse_penalty : 1;
                double weight_steer = (path.types[i] != CurveSegType::kStraight) ? weights.steer_penalty : 1.0;

                path.cost += weight_reverse * weight_steer * abs_len_unit;
                last_length = raw_lengths_unit[i];
            }
        }
        if (path.num_segs == 0)
        {
            path.types[0] = CurveSegType::kStraight;
            path.num_segs = 1;

            return path;
        }
        path.total_length_m *= turning_radius_m;
        path.cost = path.cost * turning_radius_m + path.num_cusps * weights.gear_switch_penalty;

        return path;
    }

}