#include "reconstruct.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include <opencv2/core.hpp>

namespace {

constexpr double kHomogeneousEpsilon = 1.0e-12;
constexpr double kRelativeRankEpsilon = 1.0e-12;

bool isFinitePoint(const cv::Point2d& point)
{
    return std::isfinite(point.x) && std::isfinite(point.y);
}

bool copyProjectionMatrix(const double* source, cv::Matx34d* destination)
{
    if (source == nullptr || destination == nullptr) {
        return false;
    }

    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 4; ++column) {
            const double value = source[row * 4 + column];
            if (!std::isfinite(value)) {
                return false;
            }
            (*destination)(row, column) = value;
        }
    }
    return true;
}

double projectCoordinate(const cv::Matx34d& projection,
                         int row,
                         const cv::Vec4d& homogeneousPoint)
{
    return projection(row, 0) * homogeneousPoint[0]
        + projection(row, 1) * homogeneousPoint[1]
        + projection(row, 2) * homogeneousPoint[2]
        + projection(row, 3) * homogeneousPoint[3];
}

void setError(std::string* errorMessage, const std::string& message)
{
    if (errorMessage != nullptr) {
        *errorMessage = message;
    }
}

} // namespace

bool reconstruct_points_dlt_svd(const std::vector<cv::Point2d>& leftPoints,
                                const std::vector<cv::Point2d>& rightPoints,
                                const double* projectionLeft,
                                const double* projectionRight,
                                std::vector<DltReconstructionPoint>* reconstructedPoints,
                                std::string* errorMessage)
{
    if (reconstructedPoints == nullptr) {
        setError(errorMessage, "Reconstruction output must not be null.");
        return false;
    }

    reconstructedPoints->clear();
    if (errorMessage != nullptr) {
        errorMessage->clear();
    }

    if (leftPoints.empty() || leftPoints.size() != rightPoints.size()) {
        setError(errorMessage, "Left and right point arrays must be non-empty and equally sized.");
        return false;
    }

    cv::Matx34d leftProjection;
    cv::Matx34d rightProjection;
    if (!copyProjectionMatrix(projectionLeft, &leftProjection)
        || !copyProjectionMatrix(projectionRight, &rightProjection)) {
        setError(errorMessage, "Projection matrices must contain 12 finite values.");
        return false;
    }

    reconstructedPoints->reserve(leftPoints.size());

    try {
        for (std::size_t index = 0; index < leftPoints.size(); ++index) {
            const cv::Point2d& left = leftPoints[index];
            const cv::Point2d& right = rightPoints[index];
            if (!isFinitePoint(left) || !isFinitePoint(right)) {
                std::ostringstream stream;
                stream << "Stereo point " << index << " contains NaN or Inf.";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            // For x = P*X, each image point contributes x*P3-P1 and y*P3-P2.
            // Four equations from the two cameras form the homogeneous 4x4 DLT system.
            cv::Matx44d equation;
            for (int column = 0; column < 4; ++column) {
                equation(0, column) = left.x * leftProjection(2, column)
                    - leftProjection(0, column);
                equation(1, column) = left.y * leftProjection(2, column)
                    - leftProjection(1, column);
                equation(2, column) = right.x * rightProjection(2, column)
                    - rightProjection(0, column);
                equation(3, column) = right.y * rightProjection(2, column)
                    - rightProjection(1, column);
            }

            cv::Mat singularValues;
            cv::Mat leftSingularVectors;
            cv::Mat rightSingularVectorsTransposed;
            cv::SVD::compute(cv::Mat(equation),
                             singularValues,
                             leftSingularVectors,
                             rightSingularVectorsTransposed,
                             cv::SVD::FULL_UV);

            if (singularValues.total() != 4 || singularValues.type() != CV_64F
                || rightSingularVectorsTransposed.rows != 4
                || rightSingularVectorsTransposed.cols != 4
                || rightSingularVectorsTransposed.type() != CV_64F) {
                std::ostringstream stream;
                stream << "SVD did not return a 4x4 Vt matrix for stereo point " << index << ".";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            const double largestSingularValue = singularValues.at<double>(0);
            const double thirdSingularValue = singularValues.at<double>(2);
            if (!std::isfinite(largestSingularValue) || !std::isfinite(thirdSingularValue)
                || largestSingularValue <= kHomogeneousEpsilon
                || thirdSingularValue <= largestSingularValue * kRelativeRankEpsilon) {
                std::ostringstream stream;
                stream << "Stereo point " << index
                       << " is degenerate because the DLT matrix has rank below three.";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            // OpenCV orders singular values from large to small, so Vt row 3
            // is the right singular vector for the smallest singular value.
            const cv::Vec4d homogeneous(
                rightSingularVectorsTransposed.at<double>(3, 0),
                rightSingularVectorsTransposed.at<double>(3, 1),
                rightSingularVectorsTransposed.at<double>(3, 2),
                rightSingularVectorsTransposed.at<double>(3, 3));

            if (!std::isfinite(homogeneous[0]) || !std::isfinite(homogeneous[1])
                || !std::isfinite(homogeneous[2]) || !std::isfinite(homogeneous[3])
                || std::abs(homogeneous[3]) <= kHomogeneousEpsilon) {
                std::ostringstream stream;
                stream << "Stereo point " << index
                       << " is at infinity or produced a non-finite homogeneous solution.";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            const cv::Point3d position(homogeneous[0] / homogeneous[3],
                                       homogeneous[1] / homogeneous[3],
                                       homogeneous[2] / homogeneous[3]);
            if (!std::isfinite(position.x) || !std::isfinite(position.y)
                || !std::isfinite(position.z)) {
                std::ostringstream stream;
                stream << "Stereo point " << index << " produced a non-finite 3D position.";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            const cv::Vec4d euclideanHomogeneous(position.x, position.y, position.z, 1.0);
            const double leftDepth = projectCoordinate(leftProjection, 2, euclideanHomogeneous);
            const double rightDepth = projectCoordinate(rightProjection, 2, euclideanHomogeneous);
            if (!std::isfinite(leftDepth) || !std::isfinite(rightDepth)
                || leftDepth <= kHomogeneousEpsilon
                || rightDepth <= kHomogeneousEpsilon) {
                std::ostringstream stream;
                stream << "Stereo point " << index << " failed the positive-depth check.";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            const double leftReprojectedX = projectCoordinate(leftProjection, 0, euclideanHomogeneous)
                / leftDepth;
            const double leftReprojectedY = projectCoordinate(leftProjection, 1, euclideanHomogeneous)
                / leftDepth;
            const double rightReprojectedX = projectCoordinate(rightProjection, 0, euclideanHomogeneous)
                / rightDepth;
            const double rightReprojectedY = projectCoordinate(rightProjection, 1, euclideanHomogeneous)
                / rightDepth;

            DltReconstructionPoint result;
            result.position = position;
            result.leftDepth = leftDepth;
            result.rightDepth = rightDepth;
            result.leftReprojectionError = std::hypot(leftReprojectedX - left.x,
                                                      leftReprojectedY - left.y);
            result.rightReprojectionError = std::hypot(rightReprojectedX - right.x,
                                                       rightReprojectedY - right.y);
            if (!std::isfinite(result.leftReprojectionError)
                || !std::isfinite(result.rightReprojectionError)) {
                std::ostringstream stream;
                stream << "Stereo point " << index << " produced a non-finite reprojection error.";
                setError(errorMessage, stream.str());
                reconstructedPoints->clear();
                return false;
            }

            reconstructedPoints->push_back(result);
        }
    } catch (const cv::Exception& exception) {
        reconstructedPoints->clear();
        setError(errorMessage, std::string("OpenCV SVD failed: ") + exception.what());
        return false;
    }

    return reconstructedPoints->size() == leftPoints.size();
}
