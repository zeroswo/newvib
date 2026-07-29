#ifndef RECONSTRUCT_H
#define RECONSTRUCT_H
#include <string>
#include <vector>

#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>

struct StereoCameraParameters
{
    cv::Mat K1;
    cv::Mat D1;
    cv::Mat K2;
    cv::Mat D2;
    cv::Mat R;
    cv::Mat T;
};

struct DltReconstructionPoint
{
    cv::Point3d position;
    double leftDepth = 0.0;
    double rightDepth = 0.0;
    double leftReprojectionError = 0.0;
    double rightReprojectionError = 0.0;
};

// Load stereo projection matrices. Optionally return all calibration matrices.
bool load_camerapara(const std::string& filename,
                     double* PL,
                     double* PR,
                     StereoCameraParameters* cameraParameters = nullptr);

// Convert distorted pixels to ideal pixels. The output remains in pixel units
// and is compatible with K1[I|0] and K2[R|T].
bool undistort_stereo_points(const std::vector<cv::Point2d>& leftDistorted,
                             const std::vector<cv::Point2d>& rightDistorted,
                             const StereoCameraParameters& cameraParameters,
                             std::vector<cv::Point2d>* leftUndistorted,
                             std::vector<cv::Point2d>* rightUndistorted);

// Triangulate matched, undistorted pixel coordinates with the homogeneous
// 4x4 DLT equation. The null-space vector is solved by CPU OpenCV SVD.
bool reconstruct_points_dlt_svd(const std::vector<cv::Point2d>& leftPoints,
                                const std::vector<cv::Point2d>& rightPoints,
                                const double* projectionLeft,
                                const double* projectionRight,
                                std::vector<DltReconstructionPoint>* reconstructedPoints,
                                std::string* errorMessage = nullptr);

#endif
