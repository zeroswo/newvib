#ifndef FINDCIRCLEPARAMETERS_H
#define FINDCIRCLEPARAMETERS_H
#include <algorithm>
#include <cmath>
#include <string>
struct FindCircleParameters {
#define FC_SWITCH(name, value, group, label) bool name = value;
#include "findcircleswitches.inc"
#undef FC_SWITCH
#define FC_PARAMETER(type, name, value, minimum, maximum, step, group, label, unit, control) type name = value;
#include "findcircleparameters.inc"
#undef FC_PARAMETER
};
// Before classification, approximate a 30-degree arc at the smallest permitted
// radius by its pixel count (roughly one measured edge point per pixel).
// Use the lower radius so valid inner-ring fragments are not sized as outer arcs.
inline int minimumArcPointsForClassification(const FindCircleParameters& p)
{
    constexpr double kThirtyDegreesRadians = 3.14159265358979323846 / 6.0;
    return std::max(p.enableMinContourPoints ? p.minExportedContourPoints : 3,
                    p.enableMinSemiAxis ? static_cast<int>(std::ceil(p.minSemiAxis * kThirtyDegreesRadians)) : 3);
}
inline bool validateFindCircleParameters(const FindCircleParameters& p, std::string* error = nullptr)
{
    auto fail = [error](const char* message) { if (error) *error = message; return false; };
#define FC_PARAMETER(type, name, value, minimum, maximum, step, group, label, unit, control) \
    if (!std::isfinite(static_cast<double>(p.name)) || p.name < minimum || p.name > maximum) return fail("Invalid " #name);
#include "findcircleparameters.inc"
#undef FC_PARAMETER
    if (p.enableEdgeThresholds && p.lowThreshold > p.highThreshold) return fail("Low edge threshold exceeds high threshold.");
    if (p.enableMinContourPoints && p.enableMaxContourPoints && p.minExportedContourPoints > p.maxExportedContourPoints) return fail("Invalid contour point range.");
    if (p.enableMinSemiAxis && p.enableMaxSemiAxis && p.minSemiAxis >= p.maxSemiAxis) return fail("Invalid semi-axis range.");
    if (p.enableMaxContourPoints && minimumArcPointsForClassification(p) > p.maxExportedContourPoints)
        return fail("30-degree arc point threshold exceeds maximum exported contour points.");
    if (p.enableEllipseRefit && p.residualThresholdFloor > p.residualThresholdCeiling) return fail("Invalid residual threshold range.");
    return true;
}
#endif
