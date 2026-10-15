#ifndef FINDCIRCLE_INTERNAL_H
#define FINDCIRCLE_INTERNAL_H

#include "findcircle.h"

#include <chrono>
#include <iostream>
#include <streambuf>
#include <vector>

namespace findcircle_internal {

// 内部调用顺序：
// findcircle.cu/CUDA 边缘链导出
//   -> findcircle_arc.cpp/方向分类 -> findcircle.cu/GPU 重连 -> CPU 导出、UNKNOWN 过滤
//   -> findcircle_fit.cpp/重心极角预筛、椭圆拟合、同心配对与 marker 输出。
// 本头文件只放跨编译单元共享的运行选项、计时结果和内部函数声明，
// 不作为仓库外调用接口。
using FindCircleClock = std::chrono::steady_clock;

struct FindCircleRunOptions {
    bool saveDebugImages;
    bool verboseLogs;
    const char* timingMode;
    FindCircleParameters parameters{};
};

constexpr FindCircleRunOptions kOfflineRunOptions = {
    false,
    false,
    "OFFLINE"
};

constexpr FindCircleRunOptions kDeveloperTestRunOptions = {
    true,
    true,
    "TEST"
};

class NullLogBuffer final : public std::streambuf {
protected:
    int_type overflow(int_type character) override
    {
        return traits_type::not_eof(character);
    }

    std::streamsize xsputn(const char*, std::streamsize count) override
    {
        return count;
    }

    int sync() override
    {
        return 0;
    }
};

inline std::ostream& detailLogStream(bool enabled)
{
    if (enabled) {
        return std::cout;
    }
    thread_local NullLogBuffer buffer;
    thread_local std::ostream stream(&buffer);
    return stream;
}

inline double elapsedMilliseconds(const FindCircleClock::time_point& start,
                                  const FindCircleClock::time_point& end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

struct ArcProcessingStats {
    double buildMs = 0.0;
    double debugMs = 0.0;
    double reconnectMs = 0.0;
    double flattenMs = 0.0;
    int filteredUnknownCount = 0;
};

// GPU 弧段重连输入。点按弧连续存储；direction 使用 ArcDirection。
// 已闭合弧原样保留，不参与其他弧的 pre/next 候选。
struct GpuArcDescriptor {
    int begin = 0;
    int count = 0;
    ArcDirection direction = ArcDirection::Unknown;
    bool closed = false;
};

struct GpuArcLinks {
    std::vector<int> previous;
    std::vector<int> next;
    std::vector<double> nextScore;
};

// Kasa 拟合 + 逐弧几何 RMS 评分，GPU 双向选优、互反和 UNKNOWN 冲突处理。
// 返回的边互反且每个端点至多一条；CUDA/输入错误抛出异常，不返回半成品。
// 业务阈值按值传入本次运行；数值容差和调度常量留在 findcircle.cu。
GpuArcLinks reconnectArcsGpu(const std::vector<cv::Point2d>& points,
                            const std::vector<GpuArcDescriptor>& arcs,
                            const FindCircleParameters& parameters);

ArcProcessingStats processArcContours(
    double* xpos,
    double* ypos,
    int* curveLimits,
    bool* curveClosed,
    int& pointCount,
    int& contourCount,
    int imageWidth,
    int imageHeight,
    std::vector<ArcDirection>& directions,
    const FindCircleRunOptions& options);

int fitellipseImpl(double* xpos,
                   double* ypos,
                   int* curveLimits,
                   const ArcDirection* curveDirections,
                   const bool* curveClosed,
                   std::vector<Point2D>& markers,
                   int contourCount,
                   int roiX,
                   int roiY,
                   const FindCircleRunOptions& options);

} // namespace findcircle_internal

#endif // FINDCIRCLE_INTERNAL_H
