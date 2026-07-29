#include "reconstruct.h"

#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

// ---------- 读取 OpenCV 生成的相机标定文件，构造左右投影矩阵 ----------
bool load_camerapara(const std::string& filename,
                     double* PL,
                     double* PR,
                     StereoCameraParameters* cameraParameters)
{
    if (PL == nullptr || PR == nullptr) {
        std::cerr << "Projection matrix output must not be null." << std::endl;
        return false;
    }

    cv::FileStorage fr(filename, cv::FileStorage::READ);
    if (!fr.isOpened()) {
        std::cerr << "Internal parameters file not open: " << filename << std::endl;
        return false;
    }

    cv::Mat M_L, M_R, D_L, D_R;
    cv::Mat R, T;
    fr["K1"] >> M_L;
    fr["D1"] >> D_L;
    fr["K2"] >> M_R;
    fr["D2"] >> D_R;
    fr["R"] >> R;
    fr["T"] >> T;

    if (M_L.empty() || M_R.empty() || D_L.empty() || D_R.empty()
        || R.empty() || T.empty()
        || M_L.rows != 3 || M_L.cols != 3
        || M_R.rows != 3 || M_R.cols != 3
        || R.rows != 3 || R.cols != 3
        || T.total() != 3) {
        std::cerr << "Invalid stereo calibration parameters: " << filename << std::endl;
        return false;
    }

    M_L.convertTo(M_L, CV_64F);
    D_L.convertTo(D_L, CV_64F);
    M_R.convertTo(M_R, CV_64F);
    D_R.convertTo(D_R, CV_64F);
    R.convertTo(R, CV_64F);
    T = T.reshape(1, 3);
    T.convertTo(T, CV_64F);

    if (!cv::checkRange(M_L) || !cv::checkRange(D_L)
        || !cv::checkRange(M_R) || !cv::checkRange(D_R)
        || !cv::checkRange(R) || !cv::checkRange(T)) {
        std::cerr << "Stereo calibration contains NaN or Inf: " << filename << std::endl;
        return false;
    }

    if (cameraParameters != nullptr) {
        cameraParameters->K1 = M_L.clone();
        cameraParameters->D1 = D_L.clone();
        cameraParameters->K2 = M_R.clone();
        cameraParameters->D2 = D_R.clone();
        cameraParameters->R = R.clone();
        cameraParameters->T = T.clone();
    }

    cv::Mat extrinsicLeft = cv::Mat::zeros(3, 4, CV_64F);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_64F);
    identity.copyTo(extrinsicLeft(cv::Rect(0, 0, 3, 3)));

    cv::Mat extrinsicRight;
    cv::hconcat(R, T, extrinsicRight);

    const cv::Mat paral = M_L * extrinsicLeft;
    const cv::Mat parar = M_R * extrinsicRight;

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            PL[i * 4 + j] = paral.at<double>(i, j);
            PR[i * 4 + j] = parar.at<double>(i, j);
        }
    }
    return true;
}

bool undistort_stereo_points(const std::vector<cv::Point2d>& leftDistorted,
                             const std::vector<cv::Point2d>& rightDistorted,
                             const StereoCameraParameters& cameraParameters,
                             std::vector<cv::Point2d>* leftUndistorted,
                             std::vector<cv::Point2d>* rightUndistorted)
{
    if (leftUndistorted == nullptr || rightUndistorted == nullptr) {
        std::cerr << "Undistorted point output must not be null." << std::endl;
        return false;
    }

    leftUndistorted->clear();
    rightUndistorted->clear();

    if (cameraParameters.K1.empty() || cameraParameters.D1.empty()
        || cameraParameters.K2.empty() || cameraParameters.D2.empty()) {
        std::cerr << "Camera intrinsics or distortion coefficients are empty." << std::endl;
        return false;
    }

    try {
        if (!leftDistorted.empty()) {
            cv::undistortPoints(leftDistorted,
                                *leftUndistorted,
                                cameraParameters.K1,
                                cameraParameters.D1,
                                cv::noArray(),
                                cameraParameters.K1);
        }
        if (!rightDistorted.empty()) {
            cv::undistortPoints(rightDistorted,
                                *rightUndistorted,
                                cameraParameters.K2,
                                cameraParameters.D2,
                                cv::noArray(),
                                cameraParameters.K2);
        }
    } catch (const cv::Exception& exception) {
        leftUndistorted->clear();
        rightUndistorted->clear();
        std::cerr << "Failed to undistort stereo points: " << exception.what() << std::endl;
        return false;
    }

    return leftUndistorted->size() == leftDistorted.size()
        && rightUndistorted->size() == rightDistorted.size();
}
