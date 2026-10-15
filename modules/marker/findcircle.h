#ifndef FINDCIRCLE_H
#define FINDCIRCLE_H
#include "findcircleparameters.h"
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>

// 对外公开的标志点类别，供后续左右相机匹配和跨时刻匹配直接分组。
// 顺/逆方向采用图像坐标系（x 向右、y 向下），不是数学坐标系。
enum class EllipseMarkerType {
    ClockwiseSingleEllipse = 0,
    CounterClockwiseSingleEllipse = 1,
    ConcentricEllipse = 2
};

const char* ellipseMarkerTypeName(EllipseMarkerType type);

enum class ArcDirection {
    // Unknown 只允许在内部初筛和重连阶段存在，最终 marker 不会暴露该值。
    Unknown = 0,
    Clockwise = 1,
    CounterClockwise = 2
};

enum class BoundaryPolarity {
    Unknown = 0,
    BrightInsideDarkOutside = 1,
    DarkInsideBrightOutside = 2
};

// 最终轮廓的拓扑闭合状态：原始像素闭环或 GPU 弧段索引图真正成环。
// - 顺/逆单椭圆只读取 single；
// - 同心双椭圆只读取 inner 和 outer；
// type 决定哪些字段有效，未使用字段保持 false。
struct MarkerContourClosure {
    bool single = false;
    bool inner = false;
    bool outer = false;
};

struct Point2D {
    // findcircle/fitellipse 输出已叠加传入的 ROI 偏移；调用方不要重复叠加。
    // 当前是单椭圆中心或经验融合中心，并非已做透视偏心校正的实体圆心。
    double x = 0.0;
    double y = 0.0;
    EllipseMarkerType type = EllipseMarkerType::ClockwiseSingleEllipse;
    MarkerContourClosure contourClosure;
};
void devernay(double** x, double** y, int* N, int** curve_limits,
              bool** curve_closed, int* M,
              uchar* image, uchar* gauss, int rows, int cols, double sigma, double th_high, double th_low);
int fitellipse(double* xpos, double* ypos, int* curve_limits,
               const ArcDirection* curve_directions,
               std::vector<Point2D> &markers, int M, int roix, int roiy);
/*
 * Shared runtime algorithm inputs:
 * - img: source ROI. The current CUDA path expects an 8-bit, single-channel
 *   image; findcircle clones it before passing the contiguous pixel buffer.
 * - sigma: Gaussian standard deviation in pixels. Use 0 to skip Gaussian
 *   smoothing. Larger values suppress more noise but can blur narrow gaps.
 * - th_h: high gradient-magnitude threshold that seeds hysteresis chains.
 * - th_l: low gradient-magnitude threshold used while extending a seeded
 *   chain. Both thresholds should be non-negative; reversed values are
 *   automatically swapped inside devernayImpl().
 * - markers: output container. Results are appended; the function does not
 *   clear entries already present in the vector. Every appended point exposes
 *   one of ClockwiseSingleEllipse, CounterClockwiseSingleEllipse, or
 *   ConcentricEllipse through Point2D::type. Point2D::contourClosure records
 *   the final closed/open state of the supporting single contour or the
 *   concentric marker's inner and outer contours.
 *
 * The return value is the number of markers appended by this call, or -1 for
 * an empty input image. Runtime business thresholds and defaults are centralized in
 * findcircleparameters.inc; the configuration overload exposes them to callers.
 */

// Offline entry: timing only, without debug images or detailed logs.
int findcircle(cv::Mat img, double sigma, double th_h, double th_l,
               std::vector<Point2D>& markers);
// Developer entry: same algorithm with debug images and detailed logs.
int findcircle_test(cv::Mat img, double sigma, double th_h, double th_l,
                    std::vector<Point2D>& markers);
// Runtime configuration is copied into each invocation; no mutable global parameters.
int findcircle(cv::Mat img, const FindCircleParameters& parameters, std::vector<Point2D>& markers);
int findcircle_test(cv::Mat img, const FindCircleParameters& parameters, std::vector<Point2D>& markers);
#endif
