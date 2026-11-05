#ifndef FINDCIRCLE_INTERNAL_H
#define FINDCIRCLE_INTERNAL_H

#include "findcircle.h"

#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <streambuf>
#include <vector>

namespace findcircle_internal {

// 内部调用顺序：
// findcircle.cu/CUDA 边缘链导出
//   -> findcircle_arc.cpp/方向分类 -> findcircle.cu/GPU Kasa -> CPU 合并与极角排序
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

// Immutable point ranges uploaded once per frame. Groups reference chains of
// these ranges, so growing a group does not upload its point coordinates again.
struct GpuArcDescriptor {
    int begin = 0;
    int count = 0;
    ArcDirection direction = ArcDirection::Unknown;
    bool closed = false;
};

struct GpuArcFit {
    double centerX = 0.0;
    double centerY = 0.0;
    double radius = 0.0;
    double rms = std::numeric_limits<double>::infinity();
};

struct GpuArcWorkspaceStats {
    size_t allocations = 0;
    size_t uploadedBytes = 0;
    size_t candidateFits = 0;
};

// One workspace per calling thread; allocations grow only when capacity is
// insufficient and are released with the workspace. beginFrame also handles a
// CUDA-device change. No CUDA types leak into CPU translation units.
class GpuArcWorkspace {
public:
    GpuArcWorkspace();
    ~GpuArcWorkspace();
    GpuArcWorkspace(const GpuArcWorkspace&) = delete;
    GpuArcWorkspace& operator=(const GpuArcWorkspace&) = delete;

    void beginFrame(const std::vector<cv::Point2d>& points,
                    const std::vector<GpuArcDescriptor>& arcs);
    std::vector<GpuArcFit> fitCandidates(int source,
                                        const std::vector<int>& candidates,
                                        const FindCircleParameters& parameters);
    void mergeGroups(int destination, int source);
    GpuArcWorkspaceStats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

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
