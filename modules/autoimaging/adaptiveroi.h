#ifndef ADAPTIVEROI_H
#define ADAPTIVEROI_H
#include "autoimaging.h"
#include "markermatcher.h"
#include <QString>
#include <array>

namespace autoimaging {
struct AfCalibration {
    StereoMatchContext stereo;
    cv::Size imageSize;
};
using AfCalibrations = std::array<AfCalibration, 13>;

// Every entry must refer to a measured calibration at the exact motor addresses.
bool loadAfCalibrations(const QString& manifest, const std::array<AfEntry, 13>& table,
                        AfCalibrations* result, QString* error);
bool saveAfCalibrationExample(const QString& path, const std::array<AfEntry, 13>& table, QString* error);

enum class RoiCheckPhase { CoarseAe, Autofocus };
bool shouldCheckRoi(RoiCheckPhase phase, int evaluationCount);
bool usesShortAnchor(int afIndex, const OptimizationParameters& parameters);

class AdaptiveStereoRoi {
public:
    AdaptiveStereoRoi(AfCalibrations calibrations, int paddingPixels = 64, double paddingRatio = .15);
    bool valid() const { return referenceIndex_ >= 0; }
    // Returns true only on the event which changes the score domain to ROI.
    bool discover(const std::array<cv::Mat, 2>& images, int afIndex,
                  const FindCircleParameters& detection, const MarkerMatchParameters& matching);
    bool acceptMatches(const std::array<std::vector<MarkerMatchPoint>, 2>& points,
                       const MarkerMatchResult& matches, int afIndex, const std::array<cv::Size, 2>& sizes);
    std::array<cv::Rect, 2> regions(int afIndex, const std::array<cv::Size, 2>& sizes) const;
private:
    void checkSize(int afIndex, const std::array<cv::Size, 2>& sizes) const;
    AfCalibrations calibrations_;
    int paddingPixels_;
    double paddingRatio_;
    int referenceIndex_ = -1;
    std::array<cv::Rect2d, 2> reference_;
};
}
#endif
