#include <mjnav_planners/dubins_rs_curve.hpp>
namespace mjnav_planners
{

    CurvePath makeCurvePath(const std::array<CurveSegType, 5> &raw_types,
                            const std::array<double, 5> &raw_lengths_unit,
                            double turning_radius_m,
                            const CurveCostWeights &weights = {})
    {
    }

}