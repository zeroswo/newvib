#ifndef FINDCIRCLEPARAMETERS_H
#define FINDCIRCLEPARAMETERS_H
#include <cmath>
#include <string>
struct FindCircleParameters {
#define FC_PARAMETER(type, name, value, minimum, maximum, step, group, label, unit) type name = value;
#include "findcircleparameters.inc"
#undef FC_PARAMETER
};
inline bool validateFindCircleParameters(const FindCircleParameters& p, std::string* error = nullptr)
{
    auto fail = [error](const char* message) { if (error) *error = message; return false; };
#define FC_PARAMETER(type, name, value, minimum, maximum, step, group, label, unit) \
    if (!std::isfinite(static_cast<double>(p.name)) || p.name < minimum || p.name > maximum) return fail("Invalid " #name);
#include "findcircleparameters.inc"
#undef FC_PARAMETER
    if (p.lowThreshold > p.highThreshold) return fail("Low edge threshold exceeds high threshold.");
    if (p.minExportedContourPoints > p.maxExportedContourPoints) return fail("Invalid contour point range.");
    if (p.minSemiAxis >= p.maxSemiAxis) return fail("Invalid semi-axis range.");
    if (p.residualThresholdFloor > p.residualThresholdCeiling) return fail("Invalid residual threshold range.");
    if (p.minCenterDistanceThreshold + p.centerDistanceToMinorAxis <= 0) return fail("Center tolerances cannot both be zero.");
    if (p.centerCostWeight + p.aspectCostWeight <= 0) return fail("Pairing weights cannot both be zero.");
    return true;
}
#endif
