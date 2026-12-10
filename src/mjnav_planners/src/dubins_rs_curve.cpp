#include <mjnav_planners/dubins_rs_curve.hpp>
namespace mjnav_planners
{

    CurvePath makeCurvePath(const std::array<CurveSegType, 5> &raw_types,
                            const std::array<double, 5> &raw_lengths_unit,
                            double turning_radius_m,
                            const CurveCostWeights &weights = {})
    {
        CurvePath path;
        path.turning_radius_m = turning_radius_m;
        path.total_length_m = 0;

        double last_length = 0;
        for (int i = 0; i < CurvePath::kMaxSegs; i++)
        {
            const double abs_len = std::abs(raw_lengths_unit[i]);
            if (abs_len > 0)
            {
                path.types[i] = raw_types[i];
                path.lengths_unit[i] = abs_len < CurvePath::kEpsLen ? 0 : raw_lengths_unit[i];
                if (raw_lengths_unit[i] * last_length < 0)
                    path.num_cusps++;
                path.num_segs++;
                path.total_length_m += abs_len;
            }
        }
        if (path.num_segs == 0)
        {
            path.types[0] = CurveSegType::kStraight;
            path.num_segs = 1;
            path.cost = 0;
            return path;
        }

        path.cost = turning_radius_m * weights.reverse_penalty * weights.steer_penalty * path.total_length_m + path.num_cusps * weights.reverse_penalty;

        return path;
    }

}