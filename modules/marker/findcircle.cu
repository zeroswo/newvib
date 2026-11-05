#include "findcircle.h"
#include "findcircle_internal.h"

// 本文件负责 GPU/Devernay 前端、GPU 弧段重连和顶层调度。
// 第一次阅读建议从 findcircleImpl() 开始，按以下顺序追踪：
//   图像准备 -> CUDA 亚像素边缘提取 -> 链式轮廓导出
//   -> processArcContours()（方向分类/约束搜索与Kasa合并/极角排序）
//   -> fitellipseImpl()（重心极角预筛/椭圆拟合/同心配对/结果输出）。
// CPU 端细节分别位于 findcircle_arc.cpp 和 findcircle_fit.cpp。

#include <algorithm>
#include <atomic>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <opencv2/cudaarithm.hpp>
#include <cuda_runtime.h>
#include <math_constants.h>
#include "device_launch_parameters.h"

#define TRUE 1
#define FALSE 0

using namespace cv;
using namespace findcircle_internal;

namespace {

// ============================================================================
// GPU 参数：平滑、亚像素边缘、像素链和弧段重连。
// CPU 分类和椭圆拟合参数分别位于 findcircle_arc.cpp/findcircle_fit.cpp。
// ============================================================================

// ---- A. CUDA/Devernay 前端的编译期参数 ------------------------------------
// 这些标量会直接在 __device__/__global__ 代码中使用，必须保持为编译期
// 常量，不能放进普通 host 配置对象。

// CUDA 二维线程块的单边线程数。当前 16 对应 16×16=256 线程/块。
// 调大可能减少 block 数，但会增加单块资源压力；调小会增加调度开销。
// 有效约束：>0，且平方不得超过 CUDA 的 1024 线程/块上限。
constexpr int kCudaBlockSideLength = 16;

// cu_chain_edge_points()/cu_cut_edge_points() 在中心像素周围搜索候选链点的
// 半径，单位为像素。当前 2 表示搜索 5×5 邻域。
// 调大可跨越更宽的小断口，但候选数按面积增长且更容易误连；调小更保守，
// 但可能切断相距两个像素的真实边缘。有效范围：>=1。
constexpr int kChainSearchRadiusPixels = 2;

// Devernay 亚像素极值计算需要避开的图像边界宽度，单位为像素。
// 当前算法会访问相邻梯度，因此必须至少为 2；同时不得小于成链搜索半径，
// 否则成链 kernel 可能访问图像外。它是安全边界，不是目标尺寸阈值。
constexpr int kEdgePointBorderPixels = 2;

// 梯度模局部极值比较的浮点容差倍率，实际容差为本值×DBL_EPSILON。
// 调大可减少几乎相等梯度造成的不稳定极值选择，但过大会吞掉真实微差；
// 调小更敏感，也更容易受浮点舍入影响。有效范围：>0。
constexpr double kGradientComparisonEpsilonMultiplier = 1000.0;

// ---- 弧段 GPU 重连参数 ----------------------------------------------------
// Search distance is the largest permitted diameter. The shared target-radius
// interval also gates the joint circle and downstream ellipse semi-axes.
// Candidates must fit a common circle; endpoint tangent angles are not gated.
// No standalone-RMS improvement is required: exact same-circle arcs must join.
// At least three points per arc; only the combined fit must be non-degenerate.
constexpr int kArcReconnectMinPoints = 3;
// 平移并按联合 RMS 尺度归一化后，2x2 协方差行列式下限，无量纲。
// 用于拒绝近共线的病态 Kasa 解，不是椭圆质量阈值。
constexpr double kArcReconnectMinNormalizedDeterminant = 1e-10;
// 联合点集方差的数值下限，px^2。
constexpr double kArcReconnectMinVariance = 1e-12;
// One-dimensional kernels cover the current group and its candidates.
constexpr int kArcReconnectThreads = 128;
constexpr int kArcReconnectMaxBlocks = 4096;
static_assert(kArcReconnectMinPoints >= 3 &&
                  kArcReconnectMinNormalizedDeterminant > 0.0 &&
                  kArcReconnectMinNormalizedDeterminant < 0.25 &&
                  kArcReconnectMinVariance > 0.0 &&
                  kArcReconnectThreads > 0 && kArcReconnectThreads <= 1024 &&
                  kArcReconnectMaxBlocks > 0,
              "Invalid GPU arc reconnect parameters.");

static_assert(kCudaBlockSideLength > 0 &&
                  kCudaBlockSideLength * kCudaBlockSideLength <= 1024,
              "CUDA block size must contain at most 1024 threads.");
static_assert(kChainSearchRadiusPixels >= 1,
              "Chain search radius must be at least one pixel.");
static_assert(kEdgePointBorderPixels >= 2 &&
                  kEdgePointBorderPixels >= kChainSearchRadiusPixels,
              "Edge border must be at least two pixels and cover the chain radius.");
static_assert(kGradientComparisonEpsilonMultiplier > 0.0,
              "Gradient comparison epsilon multiplier must be positive.");

// 高斯核尾部衰减与导出轮廓点数范围见 findcircleparameters.inc。

} // namespace

#ifndef FITELLIPSE_HOST_ONLY

namespace arc_reconnect_cuda {

// Centered moments and bounds; ordinary Kasa gives every measured point equal weight.
struct Moments {
    double x, y, xx, xy, yy, xq, yq;
    double minX, maxX, minY, maxY;
};

struct ArcGroup {
    int first, count;
    ArcDirection direction;
    bool closed;
};

__global__ void computeMoments(const double2* points,
                              const GpuArcDescriptor* segments,
                              const ArcGroup* groups, const int* next,
                              int first, int count, Moments* moments)
{
    for (int offset = blockIdx.x * blockDim.x + threadIdx.x;
         offset < count; offset += blockDim.x * gridDim.x) {
        const int i = first + offset;
        const ArcGroup arc = groups[i];
        Moments m = {};
        if (arc.count >= kArcReconnectMinPoints && !arc.closed) {
            const double2 origin = points[segments[arc.first].begin];
            m.minX = m.maxX = origin.x;
            m.minY = m.maxY = origin.y;
            for (int s = arc.first; s >= 0; s = next[s]) {
                const auto segment = segments[s];
                for (int k = 0; k < segment.count; ++k) {
                    const auto p = points[segment.begin + k];
                    m.x += p.x - origin.x;
                    m.y += p.y - origin.y;
                    m.minX = fmin(m.minX, p.x);
                    m.maxX = fmax(m.maxX, p.x);
                    m.minY = fmin(m.minY, p.y);
                    m.maxY = fmax(m.maxY, p.y);
                }
            }
            m.x = origin.x + m.x / arc.count;
            m.y = origin.y + m.y / arc.count;
            for (int s = arc.first; s >= 0; s = next[s]) {
                const auto segment = segments[s];
                for (int k = 0; k < segment.count; ++k) {
                    const double x = points[segment.begin + k].x - m.x;
                    const double y = points[segment.begin + k].y - m.y;
                    const double q = x * x + y * y;
                    m.xx += x * x;
                    m.xy += x * y;
                    m.yy += y * y;
                    m.xq += x * q;
                    m.yq += y * q;
                }
            }
            m.xx /= arc.count;
            m.xy /= arc.count;
            m.yy /= arc.count;
            m.xq /= arc.count;
            m.yq /= arc.count;
        }
        moments[i] = m;
    }
}

__device__ bool compatible(ArcDirection a, ArcDirection b)
{
    if (a == ArcDirection::Unknown && b == ArcDirection::Unknown)
        return false;
    return a == b || a == ArcDirection::Unknown || b == ArcDirection::Unknown;
}

__device__ double radialRms(const double2* points, const GpuArcDescriptor* segments,
                           const int* next, ArcGroup arc,
                           double meanX, double meanY, double scale,
                           double centerX, double centerY, double radius)
{
    double sum = 0.0;
    for (int s = arc.first; s >= 0; s = next[s]) {
        const auto segment = segments[s];
        for (int k = 0; k < segment.count; ++k) {
            const double x = (points[segment.begin + k].x - meanX) / scale - centerX;
            const double y = (points[segment.begin + k].y - meanY) / scale - centerY;
            const double residual = scale * (hypot(x, y) - radius);
            sum += residual * residual;
        }
    }
    return sqrt(sum / arc.count);
}

// The joint circle is solved from normalized central moments.
__device__ bool fitCircle(double xx, double xy, double yy, double tx, double ty,
                          double& scale, double& centerX, double& centerY,
                          double& radius)
{
    const double variance = xx + yy;
    if (!isfinite(variance) || variance <= kArcReconnectMinVariance)
        return false;
    scale = sqrt(variance);
    tx /= variance * scale;
    ty /= variance * scale;
    const double cxx = xx / variance;
    const double cxy = xy / variance;
    const double cyy = yy / variance;
    const double determinant = cxx * cyy - cxy * cxy;
    if (!isfinite(determinant) ||
        determinant <= kArcReconnectMinNormalizedDeterminant)
        return false;
    centerX = 0.5 * (cyy * tx - cxy * ty) / determinant;
    centerY = 0.5 * (cxx * ty - cxy * tx) / determinant;
    radius = sqrt(1.0 + centerX * centerX + centerY * centerY);
    return isfinite(centerX) && isfinite(centerY) && isfinite(radius);
}

__device__ GpuArcFit fitCandidate(const double2* points,
                                const GpuArcDescriptor* segments, const int* next,
                                ArcGroup a, ArcGroup b,
                                Moments ma, Moments mb, double searchDistance,
                                double maxRms, double minRadius, double maxRadius)
{
    const GpuArcFit rejected = {0.0, 0.0, 0.0, CUDART_INF};
    if (a.closed || b.closed || a.count < kArcReconnectMinPoints ||
        b.count < kArcReconnectMinPoints || !compatible(a.direction, b.direction))
        return rejected;
    // Conservative range search using point-set bounds, independent of endpoints.
    const double dx = fmax(0.0, fmax(ma.minX - mb.maxX, mb.minX - ma.maxX));
    const double dy = fmax(0.0, fmax(ma.minY - mb.maxY, mb.minY - ma.maxY));
    if (hypot(dx, dy) > searchDistance) return rejected;

    const double wa = static_cast<double>(a.count) / (static_cast<double>(a.count) + b.count);
    const double wb = 1.0 - wa;
    const double meanX = ma.x + wb * (mb.x - ma.x);
    const double meanY = ma.y + wb * (mb.y - ma.y);
    const double ax = ma.x - meanX, ay = ma.y - meanY;
    const double bx = mb.x - meanX, by = mb.y - meanY;
    const double xx = wa * (ma.xx + ax * ax) + wb * (mb.xx + bx * bx);
    const double xy = wa * (ma.xy + ax * ay) + wb * (mb.xy + bx * by);
    const double yy = wa * (ma.yy + ay * ay) + wb * (mb.yy + by * by);
    const double tx = wa * (ma.xq + ax * (ma.xx + ma.yy) +
        2.0 * (ma.xx * ax + ma.xy * ay) + ax * (ax * ax + ay * ay)) +
        wb * (mb.xq + bx * (mb.xx + mb.yy) +
        2.0 * (mb.xx * bx + mb.xy * by) + bx * (bx * bx + by * by));
    const double ty = wa * (ma.yq + ay * (ma.xx + ma.yy) +
        2.0 * (ma.xy * ax + ma.yy * ay) + ay * (ax * ax + ay * ay)) +
        wb * (mb.yq + by * (mb.xx + mb.yy) +
        2.0 * (mb.xy * bx + mb.yy * by) + by * (bx * bx + by * by));
    double scale, centerX, centerY, radius;
    if (!fitCircle(xx, xy, yy, tx, ty, scale, centerX, centerY, radius)) return rejected;
    const double radiusPixels = scale * radius;
    const double tolerance = 1e-9 * fmax(1.0, isfinite(maxRadius) ? maxRadius : radiusPixels);
    if (radiusPixels < minRadius - tolerance || radiusPixels > maxRadius + tolerance)
        return rejected;
    const double ea = radialRms(points, segments, next, a, meanX, meanY, scale, centerX, centerY, radius);
    const double eb = radialRms(points, segments, next, b, meanX, meanY, scale, centerX, centerY, radius);
    // Retain the existing RMS acceptance metric: both the whole current group
    // and the candidate must agree with this one jointly fitted circle.
    const double rms = fmax(ea, eb);
    if (!isfinite(ea) || !isfinite(eb) || !isfinite(rms) || rms > maxRms) return rejected;
    return {meanX + scale * centerX, meanY + scale * centerY, radiusPixels, rms};
}

__global__ void fitCandidates(const double2* points, const GpuArcDescriptor* segments,
                             const ArcGroup* groups, const int* next,
                             const Moments* moments, int source,
                             const int* candidates, int count, GpuArcFit* fits,
                             double searchDistance, double maxRms,
                             double minRadius, double maxRadius)
{
    for (int i = blockIdx.x * blockDim.x + threadIdx.x;
         i < count; i += blockDim.x * gridDim.x) {
        const int target = candidates[i];
        fits[i] = fitCandidate(points, segments, next, groups[source], groups[target],
                          moments[source], moments[target],
                         searchDistance, maxRms, minRadius, maxRadius);
    }
}

void checked(cudaError_t error, const char* operation)
{
    if (error != cudaSuccess)
        throw std::runtime_error(std::string("GPU arc reconnect: ") + operation +
                                 ": " + cudaGetErrorString(error));
}

template<class T> class DeviceBuffer {
public:
    DeviceBuffer() = default;
    bool reserve(size_t count) {
        if (count <= capacity_) return false;
        const size_t limit = (std::numeric_limits<size_t>::max)() / sizeof(T);
        if (count > limit)
            throw std::length_error("GPU arc reconnect buffer overflow");
        const size_t capacity = (std::max)(count, capacity_ <= limit / 2 ? capacity_ * 2 : limit);
        T* replacement = nullptr;
        checked(cudaMalloc(reinterpret_cast<void**>(&replacement), capacity * sizeof(T)), "allocate");
        if (data_) cudaFree(data_);
        data_ = replacement;
        capacity_ = capacity;
        return true;
    }
    ~DeviceBuffer() { release(); }
    void release() noexcept {
        if (data_) cudaFree(data_);
        data_ = nullptr;
        capacity_ = 0;
    }
    DeviceBuffer(const DeviceBuffer&) = delete;
    DeviceBuffer& operator=(const DeviceBuffer&) = delete;
    T* get() const { return data_; }
private:
    T* data_ = nullptr;
    size_t capacity_ = 0;
};

int blocksFor(size_t count)
{
    const size_t blocks = (count - 1) / kArcReconnectThreads + 1;
    return static_cast<int>(std::min(blocks, static_cast<size_t>(kArcReconnectMaxBlocks)));
}

} // namespace arc_reconnect_cuda

namespace findcircle_internal {
using namespace arc_reconnect_cuda;

struct GpuArcWorkspace::Impl {
    int device = -1;
    cudaStream_t stream = nullptr;
    DeviceBuffer<double2> points;
    DeviceBuffer<GpuArcDescriptor> segments;
    DeviceBuffer<ArcGroup> groups;
    DeviceBuffer<int> next, candidates;
    DeviceBuffer<arc_reconnect_cuda::Moments> moments;
    DeviceBuffer<GpuArcFit> fits;
    // Keep host copy sources alive until asynchronous transfers complete.
    std::vector<double2> hostPoints;
    std::vector<GpuArcDescriptor> hostSegments;
    std::vector<ArcGroup> hostGroups;
    std::vector<int> hostNext, tails, hostCandidates;
    std::vector<unsigned char> active;
    GpuArcWorkspaceStats counters;

    Impl() {
        checked(cudaGetDevice(&device), "get device");
        checked(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking), "create stream");
    }
    ~Impl() {
        int previous = device;
        const bool restore = cudaGetDevice(&previous) == cudaSuccess && previous != device;
        if (restore) cudaSetDevice(device);
        if (stream) cudaStreamSynchronize(stream);
        points.release(); segments.release(); groups.release(); next.release();
        candidates.release(); moments.release(); fits.release();
        if (stream) cudaStreamDestroy(stream);
        if (restore) cudaSetDevice(previous);
    }
    template<class T> void upload(T* destination, const T* source, size_t count) {
        if (!count) return;
        checked(cudaMemcpyAsync(destination, source, count * sizeof(T),
                                cudaMemcpyHostToDevice, stream), "upload frame/update");
        counters.uploadedBytes += count * sizeof(T);
    }
    void requireGroup(int id) const {
        if (id < 0 || static_cast<size_t>(id) >= hostGroups.size() || !active[id])
            throw std::invalid_argument("Invalid or inactive GPU arc group");
    }
};

GpuArcWorkspace::GpuArcWorkspace() = default;
GpuArcWorkspace::~GpuArcWorkspace() = default;

void GpuArcWorkspace::beginFrame(const std::vector<cv::Point2d>& points,
                                const std::vector<GpuArcDescriptor>& arcs)
{
    if (arcs.size() > static_cast<size_t>((std::numeric_limits<int>::max)()) ||
        points.size() > static_cast<size_t>((std::numeric_limits<int>::max)()))
        throw std::length_error("GPU arc fit input exceeds int indexing");
    for (const auto& arc : arcs) {
        if (arc.begin < 0 || arc.count < 0 || static_cast<size_t>(arc.begin) > points.size() ||
            static_cast<size_t>(arc.count) > points.size() - static_cast<size_t>(arc.begin) ||
            (arc.direction != ArcDirection::Unknown && arc.direction != ArcDirection::Clockwise &&
             arc.direction != ArcDirection::CounterClockwise))
            throw std::invalid_argument("Invalid GPU arc descriptor");
    }
    int device = -1;
    checked(cudaGetDevice(&device), "get device");
    if (!impl_ || impl_->device != device) impl_ = std::make_unique<Impl>();
    auto& w = *impl_;
    checked(cudaStreamSynchronize(w.stream), "finish previous frame");
    w.counters = {};
    w.hostPoints.clear();
    w.hostPoints.reserve(points.size());
    for (const auto& p : points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
            throw std::invalid_argument("Non-finite GPU arc point");
        w.hostPoints.push_back(make_double2(p.x, p.y));
    }
    w.hostSegments = arcs;
    w.hostGroups.resize(arcs.size());
    w.hostNext.assign(arcs.size(), -1);
    w.tails.resize(arcs.size());
    w.active.assign(arcs.size(), 1);
    for (int i = 0; i < static_cast<int>(arcs.size()); ++i) {
        w.hostGroups[i] = {i, arcs[i].count, arcs[i].direction, arcs[i].closed};
        w.tails[i] = i;
    }
    w.counters.allocations += w.points.reserve(points.size());
    w.counters.allocations += w.segments.reserve(arcs.size());
    w.counters.allocations += w.groups.reserve(arcs.size());
    w.counters.allocations += w.next.reserve(arcs.size());
    w.counters.allocations += w.candidates.reserve(arcs.size());
    w.counters.allocations += w.moments.reserve(arcs.size());
    w.counters.allocations += w.fits.reserve(arcs.size());
    w.upload(w.points.get(), w.hostPoints.data(), points.size());
    w.upload(w.segments.get(), w.hostSegments.data(), arcs.size());
    w.upload(w.groups.get(), w.hostGroups.data(), arcs.size());
    w.upload(w.next.get(), w.hostNext.data(), arcs.size());
    if (!arcs.empty()) {
        computeMoments<<<blocksFor(arcs.size()), kArcReconnectThreads, 0, w.stream>>>(
            w.points.get(), w.segments.get(), w.groups.get(), w.next.get(),
            0, static_cast<int>(arcs.size()), w.moments.get());
        checked(cudaGetLastError(), "initial moments launch");
    }
}

std::vector<GpuArcFit> GpuArcWorkspace::fitCandidates(
    int source, const std::vector<int>& candidates, const FindCircleParameters& parameters)
{
    if (!impl_) throw std::logic_error("GPU arc frame not initialized");
    auto& w = *impl_;
    w.requireGroup(source);
    if (candidates.size() > w.hostGroups.size())
        throw std::length_error("Too many GPU arc candidates");
    for (int target : candidates) {
        w.requireGroup(target);
        if (target == source) throw std::invalid_argument("Arc cannot match itself");
    }
    std::vector<GpuArcFit> result(candidates.size());
    if (candidates.empty()) return result;
    w.hostCandidates = candidates;
    w.upload(w.candidates.get(), w.hostCandidates.data(), candidates.size());
    arc_reconnect_cuda::fitCandidates<<<blocksFor(candidates.size()), kArcReconnectThreads, 0, w.stream>>>(
        w.points.get(), w.segments.get(), w.groups.get(), w.next.get(), w.moments.get(),
        source, w.candidates.get(), static_cast<int>(candidates.size()), w.fits.get(),
        parameters.enableMaxSemiAxis ? 2.0 * parameters.maxSemiAxis : std::numeric_limits<double>::infinity(),
        parameters.reconnectMaxRms,
        parameters.enableMinSemiAxis ? parameters.minSemiAxis : 0.0,
        parameters.enableMaxSemiAxis ? parameters.maxSemiAxis : std::numeric_limits<double>::infinity());
    checked(cudaGetLastError(), "candidate fit launch");
    checked(cudaMemcpyAsync(result.data(), w.fits.get(), result.size() * sizeof(GpuArcFit),
                            cudaMemcpyDeviceToHost, w.stream), "copy candidate fits");
    checked(cudaStreamSynchronize(w.stream), "finish candidate fits");
    w.counters.candidateFits += candidates.size();
    return result;
}

void GpuArcWorkspace::mergeGroups(int destination, int source)
{
    if (!impl_) throw std::logic_error("GPU arc frame not initialized");
    auto& w = *impl_;
    w.requireGroup(destination);
    w.requireGroup(source);
    if (destination == source) throw std::invalid_argument("Arc cannot merge itself");
    auto& a = w.hostGroups[destination];
    const auto& b = w.hostGroups[source];
    if (a.count > (std::numeric_limits<int>::max)() - b.count)
        throw std::length_error("GPU arc group point count overflow");
    const int tail = w.tails[destination];
    w.hostNext[tail] = b.first;
    w.tails[destination] = w.tails[source];
    a.count += b.count;
    if (a.direction == ArcDirection::Unknown) a.direction = b.direction;
    w.active[source] = 0;
    w.upload(w.next.get() + tail, w.hostNext.data() + tail, 1);
    w.upload(w.groups.get() + destination, w.hostGroups.data() + destination, 1);
    // Recompute only this group, preserving the original point accumulation
    // order rather than introducing rounding differences with algebraic merges.
    computeMoments<<<1, 1, 0, w.stream>>>(w.points.get(), w.segments.get(),
        w.groups.get(), w.next.get(), destination, 1, w.moments.get());
    checked(cudaGetLastError(), "merged moments launch");
}

GpuArcWorkspaceStats GpuArcWorkspace::stats() const
{
    return impl_ ? impl_->counters : GpuArcWorkspaceStats{};
}

} // namespace findcircle_internal

// 计算 a > b ，考虑由于双精度数表示引起的舍入误差
__device__
    int ifgreater(double a, double b) {
    if (a <= b) return FALSE;
    if ((a - b) <
        kGradientComparisonEpsilonMultiplier * DBL_EPSILON) return FALSE;
    return TRUE;
}

// Euclidean distance between x1,y1 and x2,y2
__device__
    double dist(double x1, double y1, double x2, double y2) {
    return sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

__device__
    double chain(int from, int to, double* Ex, double* Ey, double* Gx, double* Gy,
                 int rows, int cols) {
    double dx, dy;

    // 检查点是否不同且有效边缘点，否则返回无效链接
    if (from == to) {
        // 相同的像素，不是有效的链接
        return 0.0;
    }

    if (Ex[from] < 0.0 || Ey[from] < 0.0 || Ex[to] < 0.0 || Ey[to] < 0.0) {
        // 其中一个不是边缘点，不是有效的链接
        return 0.0;
    }

    dx = Ex[to] - Ex[from];
    dy = Ey[to] - Ey[from];
    const double length = hypot(dx, dy);
    const double fromNorm = hypot(Gx[from], Gy[from]);
    const double toNorm = hypot(Gx[to], Gy[to]);
    if (length <= 1e-12 || fromNorm <= 1e-12 || toNorm <= 1e-12)
        return 0.0;
    const double first = (Gy[from] * dx - Gx[from] * dy) / (fromNorm * length);
    const double second = (Gy[to] * dx - Gx[to] * dy) / (toNorm * length);
    if (first * second <= 0.0) return 0.0;
    // Keep the original forward/backward convention and a soft alignment
    // preference, without an angle cutoff.
    const double score = fabs(first * second) / length;
    return first > 0.0 ? score : -score;
}

// 计算长度为 n、标准差西格玛并以值平均值为中心的高斯核。
__global__
    void cu_gaussian_kernel(double* pfGaussFilter, int n, double sigma, double mean) {
    double sum = 0.0;
    double val;
    int x, i;

    for (i = 0; i < n; i++) {
        val = ((double)i - mean) / sigma;
        pfGaussFilter[i] = exp(-0.5 * val * val);
        sum += pfGaussFilter[i];

    }
    //Normalization
    if (sum > 0.0) {
        for (i = 0; i < n; i++) {
            pfGaussFilter[i] /= sum;
        }
    }
}

/* Filter an image with a Gaussian kernel of parameter sigma. return a pointer
*	 to a newly allocated filtered image, of the same size as the input image.
*/
// X axis convolution
__global__
    void cu_gaussian_filterX(uchar* image, int rows, int cols, double* kernel, double* tmp, int offset, int n, double val) {
    int x, y, z, i, j, nx2, ny2;

    x = blockIdx.x * blockDim.x + threadIdx.x;
    y = blockIdx.y * blockDim.y + threadIdx.y;

    // nx2是图像的两倍宽度。这个变量用于处理滚动的边界情况，以保持卷积操作在图像边界上的一致性。
    nx2 = 2 * rows;

    if ((x < rows) && (y < cols)) {
        for (z = 0; z < n; z++) {
            j = x - offset + z;

            // Symmetry boundary condition
            while (j < 0) {
                j += nx2;
            }
            while (j >= nx2) {
                j -= nx2;
            }
            if (j >= rows) {
                j = nx2 - 1 - j;
            }
            val += (double)image[j + y * rows] * kernel[z];
        }
        tmp[x + y * rows] = val;
    }
}

// Y axis convolution
__global__
    void cu_gaussian_filterY(uchar* out, int rows, int cols, double* kernel, double* tmp, int offset, int n, double val) {
    int x, y, z, i, j, ny2;

    x = blockIdx.x * blockDim.x + threadIdx.x;
    y = blockIdx.y * blockDim.y + threadIdx.y;

    // Auxiliary variables for the double of the image size
    ny2 = 2 * cols;

    if ((x < rows) && (y < cols)) {
        for (z = 0; z < n; z++) {
            j = y - offset + z;

            //Symmetry boundary condition
            while (j < 0) {
                j += ny2;
            }
            while (j >= ny2) {
                j -= ny2;
            }
            if (j >= cols) {
                j = ny2 - 1 - j;
            }
            val += tmp[x + j * rows] * kernel[z];
        }
        out[x + y * rows] = (uchar)val;
    }
}

/* 计算图像梯度，给出其 x 和 y 分量以及模量
*	 Gx、Gy 和 modG 必须已经分配。
*/
__global__
    void cu_compute_gradient(double* Gx, double* Gy, double* modG, uchar* image, int rows, int cols) {
    int x, y;
    x = blockIdx.x * blockDim.x + threadIdx.x + 1;
    y = blockIdx.y * blockDim.y + threadIdx.y + 1;
    //确保当前线程不会处理图像最外层的边缘像素,因为梯度计算需要使用相邻像素，而边缘像素没有完整的相邻像素
    if ((x < (rows - 1)) && (y < (cols - 1))) {
        // 梯度计算,X方向梯度: 右侧像素值减左侧像素值,Y方向梯度: 下方像素值减上方像素值
        Gx[x + y * rows] = (double)image[(x + 1) + y * rows] - (double)image[(x - 1) + y * rows];
        Gy[x + y * rows] = (double)image[x + (y + 1) * rows] - (double)image[x + (y - 1) * rows];
        modG[x + y * rows] = sqrt(Gx[x + y * rows] * Gx[x + y * rows] + Gy[x + y * rows] * Gy[x + y * rows]);
    }
}

// 使用Devernay方法计算亚像素边缘点。
__global__
    void cu_compute_edge_points(double* Ex, double* Ey, double* modG, double* Gx, double* Gy, int rows, int cols) {
    int x, y;

    x = blockIdx.x * blockDim.x + threadIdx.x +
        kEdgePointBorderPixels;
    y = blockIdx.y * blockDim.y + threadIdx.y +
        kEdgePointBorderPixels;

    // Explore pixels inside a 2 pixel margin (so modG[x,y +/- 1,1] is defined) */
    if ((x < (rows - kEdgePointBorderPixels)) &&
        (y < (cols - kEdgePointBorderPixels))) {
        int Dx = 0;                     	 // 插值沿着Dx,Dy
        int Dy = 0;                     	 // 将在下面选择
        double mod = modG[x + y * rows];     // 像素处的模组
        double L = modG[x - 1 + y * rows];   // 左侧像素处的 ModG
        double R = modG[x + 1 + y * rows];   // 右侧像素处的 ModG
        double U = modG[x + (y + 1) * rows]; // 像素向上的模组
        double D = modG[x + (y - 1) * rows]; // 像素以下的模组
        double gx = fabs(Gx[x + y * rows]);  // Gx的绝对值
        double gy = fabs(Gy[x + y * rows]);  // Gy的绝对值

        if (ifgreater(mod, L) && !ifgreater(R, mod) && gx >= gy) {
            Dx = 1;
        }// 水平
        else if (ifgreater(mod, D) && !ifgreater(U, mod) && gx <= gy) {
            Dy = 1;
        }// 垂直

        if (Dx > 0 || Dy > 0) {
            // 偏移值以 [-0.5， 0.5] 为单位
            double a = modG[x - Dx + (y - Dy) * rows];
            double b = modG[x + y * rows];
            double c = modG[x + Dx + (y + Dy) * rows];
            double offset = 0.5 * (a - c) / (a - b - b + c);

            // 存储边缘点
            Ex[x + y * rows] = x + offset * Dx;
            Ey[x + y * rows] = y + offset * Dy;
        }
    }
}

// 边缘点链
__global__
    void cu_chain_edge_points(int* next, int* prev, double* Ex, double* Ey, double* Gx, double* Gy,
                              int rows, int cols) {
    int x, y, i, j, alt;
    int dx, dy, to;

    x = blockIdx.x * blockDim.x + threadIdx.x +
        kChainSearchRadiusPixels;
    y = blockIdx.y * blockDim.y + threadIdx.y +
        kChainSearchRadiusPixels;

    // Try each point to make local chains
    // 2 pixel margin to include the tested neighbors
    if (x < (rows - kChainSearchRadiusPixels) &&
        y < (cols - kChainSearchRadiusPixels)) {
        if (Ex[x + y * rows] >= 0.0 && Ey[x + y * rows] >= 0.0) {
            int from = x + y * rows;  // 要链接的边缘点
            double fwd_s = 0.0;  	  // 最佳正向链接得分
            double bck_s = 0.0;     // 最佳反向链接得分
            int fwd = -1;           // 最佳正向链接的边缘点
            int bck = -1;           // 最佳后向链接的边缘点

            /* 尝试所有相邻的像素相距两个或更小.
                在大多数情况下，查找将两个像素链接在一起的候选项足,
                获得准确描述边缘的良好边缘点链。
            */
            for (i = -kChainSearchRadiusPixels;
                 i <= kChainSearchRadiusPixels; i++) {
                for (j = -kChainSearchRadiusPixels;
                     j <= kChainSearchRadiusPixels; j++) {
                    to = x + i + (y + j) * rows; // 要链接的候选边缘点

                    double s = chain(from, to, Ex, Ey, Gx, Gy, rows, cols);

                    if (s > fwd_s) { // 发现更好的正向链接
                        fwd_s = s;
                        fwd = to;
                    }
                    else if (s < bck_s) { // 发现更好的反向链接
                        bck_s = s;
                        bck = to;
                    }
                }
            }

            if (fwd > 0) {
                next[from] = fwd;					// 设置下一个 from-fwd 链接
            }
            if (bck > 0) {
                prev[from] = bck;				// 设置上一个 bck-from 链接
            }
        }
    }
}


__global__
    void cu_cut_edge_points(int* next, int* prev, double* Ex, double* Ey, double* Gx, double* Gy,
                            int rows, int cols) {
    int x, y, i, j, alt;
    int dx, dy, to;

    x = blockIdx.x * blockDim.x + threadIdx.x +
        kChainSearchRadiusPixels;
    y = blockIdx.y * blockDim.y + threadIdx.y +
        kChainSearchRadiusPixels;

    if (x < (rows - kChainSearchRadiusPixels) &&
        y < (cols - kChainSearchRadiusPixels)) {
        if (Ex[x + y * rows] >= 0.0 && Ey[x + y * rows] >= 0.0) {
            int center = x + y * rows;
            int temp_next = -1;
            int temp_prev = -1;

            if (x < (rows - kChainSearchRadiusPixels) &&
                y < (cols - kChainSearchRadiusPixels)) {
                for (i = -kChainSearchRadiusPixels;
                     i <= kChainSearchRadiusPixels; i++) {
                    for (j = -kChainSearchRadiusPixels;
                         j <= kChainSearchRadiusPixels; j++) {
                        to = x + i + (y + j) * rows;
                        if (next[to] == center) {
                            if (temp_next >= 0) {
                                // Compare magnitude: incoming links have a
                                // negative score when viewed from the center.
                                if (fabs(chain(center, to, Ex, Ey, Gx, Gy, rows, cols)) >
                                    fabs(chain(center, temp_next, Ex, Ey, Gx, Gy, rows, cols))) {
                                    next[temp_next] = -1;
                                    temp_next = to;
                                }
                                else {
                                    next[to] = -1;
                                }
                            }
                            else {
                                temp_next = to;
                            }
                        }

                        if (prev[to] == center) {
                            if (temp_prev >= 0) {
                                if (fabs(chain(center, to, Ex, Ey, Gx, Gy, rows, cols)) >
                                    fabs(chain(center, temp_prev, Ex, Ey, Gx, Gy, rows, cols))) {
                                    prev[temp_prev] = -1;
                                    temp_prev = to;
                                }
                                else {
                                    prev[to] = -1;
                                }
                            }
                            else {
                                temp_prev = to;
                            }
                        }
                    }
                }
            }
        }
    }
}


// 删除 current -> candidate 这一对互反链接。两个数组元素位于不同地址，
// CUDA 不能用一条原子指令同时修改它们，因此在同一分支中依次做两次
// 带期望旧值的 atomicCAS。调用前的互反筛选保证正常情况下两次都会成功；
// 即使链接已被并发线程删除，也不会误删后来不再指向对方的字段。
__device__
    void disconnect_next_pair(int* next, int* prev,
                              int current, int candidate) {
    if (atomicCAS(&next[current], candidate, -1) == candidate) {
        atomicCAS(&prev[candidate], current, -1);
    }
}

// 删除 candidate -> current 这一对互反链接；也就是 current 的 prev 与
// candidate 的 next。和正向版本一样，只删除仍然互相指向的原值。
__device__
    void disconnect_prev_pair(int* next, int* prev,
                              int current, int candidate) {
    if (atomicCAS(&prev[current], candidate, -1) == candidate) {
        atomicCAS(&next[candidate], current, -1);
    }
}

// 在进入双阈值滞后之前建立互反不变量。每个线程对应一个像素节点；
// 非边缘像素的 next/prev 本来就是 -1，因此自然跳过。若当前节点保存的
// next 或 prev 没有得到目标节点的反向确认，只清除当前节点自己的字段，
// 不修改它所指向节点的任何链接。
__global__
    void cu_filter_nonreciprocal_links(int* next, int* prev,
                                       int rows, int cols) {
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= rows || y >= cols) {
        return;
    }

    const int idx = x + y * rows;
    const int pixelCount = rows * cols;

    const int previous = atomicAdd(&prev[idx], 0);
    if (previous >= 0 &&
        (previous >= pixelCount ||
         atomicAdd(&next[previous], 0) != idx)) {
        atomicCAS(&prev[idx], previous, -1);
    }

    const int following = atomicAdd(&next[idx], 0);
    if (following >= 0 &&
        (following >= pixelCount ||
         atomicAdd(&prev[following], 0) != idx)) {
        atomicCAS(&next[idx], following, -1);
    }
}

__global__
    void cu_thresholds_with_hysteresis(int* next, int* prev, double* modG, int rows, int cols, double th_h, double th_l, int* valid) {
    int x, y;

    x = blockIdx.x * blockDim.x + threadIdx.x;
    y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= rows || y >= cols) {
        return;
    }
    int idx = x + y * rows;
    const int pixelCount = rows * cols;
    const int previous = atomicAdd(&prev[idx], 0);
    const int following = atomicAdd(&next[idx], 0);

    // 多个高阈值 seed 可以同时开始，但每个普通点只有成功把 valid 从 0
    // 原子改为 1 的传播前沿可以继续，因此不会并发重复遍历同一段链。
    if ((previous >= 0 || following >= 0) &&
        modG[idx] >= th_h &&
        atomicCAS(&valid[idx], FALSE, TRUE) == FALSE) {
        int current = idx;
        while (current >= 0 && current < pixelCount) {
            const int candidate = atomicAdd(&next[current], 0);
            if (candidate < 0 || candidate >= pixelCount) {
                break;
            }
            if (modG[candidate] < th_l) {
                // 低于弱阈值时一次处理整对连接，不留下单向引用。
                disconnect_next_pair(next, prev, current, candidate);
                break;
            }
            if (atomicCAS(&valid[candidate], FALSE, TRUE) != FALSE) {
                break;
            }
            current = candidate;
        }

        current = idx;
        while (current >= 0 && current < pixelCount) {
            const int candidate = atomicAdd(&prev[current], 0);
            if (candidate < 0 || candidate >= pixelCount) {
                break;
            }
            if (modG[candidate] < th_l) {
                // 反向传播同样成对删除 current.prev 与 candidate.next。
                disconnect_prev_pair(next, prev, current, candidate);
                break;
            }
            if (atomicCAS(&valid[candidate], FALSE, TRUE) != FALSE) {
                break;
            }
            current = candidate;
        }
    }
}


#endif // FITELLIPSE_HOST_ONLY

/* 创建由 X、Y、curve_limits 和 curve_closed 组成的链式边缘点列表。
 * curve_closed[i] 与第 i 段轮廓一一对应：true 表示 next/prev 构成闭环，
 * false 表示轮廓至少有一个链端。它还计算 N(边缘点数量)和 M(曲线数量)。
 */
void list_chained_edge_points(double** x, double** y, int* N, int** curve_limits,
                               bool** curve_closed, int* M, int* next, int* prev,
                               const int* valid, double* Ex, double* Ey,
                               int rows, int cols,
                               bool verboseLogs, const FindCircleParameters& parameters)
{
    std::ostream& detailLog = detailLogStream(verboseLogs);
    // Initialize output: x, y, curve_limits, curve_closed, N, and M
    const int pixelCount = rows * cols;
    *x = (double*)malloc(pixelCount * sizeof(double));
    *y = (double*)malloc(pixelCount * sizeof(double));
    *curve_limits = (int*)malloc(pixelCount * sizeof(int));
    *curve_closed = (bool*)malloc(pixelCount * sizeof(bool));
    *N = 0;
    *M = 0;
    (*curve_limits)[0] = 0;
    std::vector<unsigned char> visited(pixelCount, 0);

    // Copy chained edge points to output
    for (int index = 0; index < pixelCount; ++index) {
        // valid 是双阈值滞后产生的最终成员标记。未通过筛选的节点即使仍
        // 保留旧 next/prev，也不参与链头搜索和轮廓导出。
        if (valid[index] == FALSE || visited[index] != 0 ||
            (prev[index] < 0 && next[index] < 0)) {
            continue;
        }

        // 开链沿 prev 找到真正首点；闭环沿 prev 最多 pixelCount 步会回到 index，
        // 此时任选 index 作为首点即可。步数上限同时防止损坏链无限循环。
        int start = index;
        int cursor = index;
        bool prevWalkClosed = false;
        for (int step = 0; step < pixelCount; ++step) {
            const int previous = prev[cursor];
            if (previous < 0 || previous >= pixelCount ||
                valid[previous] == FALSE) {
                start = cursor;
                break;
            }
            if (previous == index) {
                start = index;
                prevWalkClosed = true;
                break;
            }
            cursor = previous;
        }

        std::vector<int> chainIndices;
        chainIndices.reserve(128);
        cursor = start;
        bool returnedToStart = false;
        bool malformedCycle = false;
        for (int step = 0; step < pixelCount; ++step) {
            if (cursor < 0 || cursor >= pixelCount) {
                break;
            }
            if (visited[cursor] != 0) {
                returnedToStart = cursor == start;
                malformedCycle = !returnedToStart;
                break;
            }
            visited[cursor] = 1;
            chainIndices.push_back(cursor);
            const int following = next[cursor];
            if (following == start) {
                returnedToStart = true;
                break;
            }
            if (following < 0 || following >= pixelCount ||
                valid[following] == FALSE) {
                break;
            }
            cursor = following;
        }
        const bool isClosed = prevWalkClosed && returnedToStart;

        // visited 在整个导出阶段保持为 1，外层扫描因此不会重复导出本段；
        // next/prev 不再作为“已处理”标记，也不需要为了去重而被清空。

        const int chainPointCount = static_cast<int>(chainIndices.size());
        if (malformedCycle ||
            (parameters.enableMinContourPoints && chainPointCount < parameters.minExportedContourPoints) ||
            (parameters.enableMaxContourPoints && chainPointCount > parameters.maxExportedContourPoints)) {
            continue;
        }

        const int contourIndex = *M;
        const int contourStart = *N;
        (*curve_limits)[contourIndex] = contourStart;
        (*curve_closed)[contourIndex] = isClosed;
        for (int chainIndex : chainIndices) {
            (*x)[*N] = Ex[chainIndex];
            (*y)[*N] = Ey[chainIndex];
            ++(*N);
        }
        ++(*M);
        (*curve_limits)[*M] = *N;

        detailLog << "[curve_closure] contour=" << contourIndex
                  << " points=" << (*N - contourStart)
                  << " topology=" << (isClosed ? "CLOSED" : "OPEN")
                  << std::endl;
    }
}



#ifndef FITELLIPSE_HOST_ONLY

void devernayImpl(double** x, double** y, int* N, int** curve_limits,
                  bool** curve_closed, int* M,
                  uchar* image, uchar* gauss, int rows, int cols,
                  double sigma, double th_high, double th_low,
                  const FindCircleRunOptions& options) {
    const auto devernayTotalStart = FindCircleClock::now();
    std::ostream& detailLog = detailLogStream(options.verboseLogs);
    auto stageStart = devernayTotalStart;
    double setupMs = 0.0;
    double gradientEdgeMs = 0.0;
    double edgeDebugMs = 0.0;
    double chainCutMs = 0.0;
    double chainDebugMs = 0.0;
    double hysteresisMs = 0.0;
    double finalDebugMs = 0.0;
    double exportMs = 0.0;
    double cleanupMs = 0.0;

    if (!options.parameters.enableGaussianSmoothing) sigma = 0.0;
    if (!options.parameters.enableEdgeThresholds) th_high = th_low = 0.0;
    if (th_high < th_low) {
        std::swap(th_high, th_low);
    }
    // 计时行始终使用帧号；只有 TEST 模式会把同一帧号用于调试文件名。
    static std::atomic<int> debugFrameId{0};
    const int frame_id = debugFrameId.fetch_add(1, std::memory_order_relaxed);

    // 高斯核截断半径由本次运行的 sigma 与尾部衰减量共同决定。
    const double precision =
        options.parameters.gaussianTailLog10Attenuation;
    int offset, n;
    offset = (int)ceil(
        sigma * sqrt(2.0 * precision * log(10.0)));
    n = 1 + 2 * offset; // 高斯核尺寸
    double val = 0.0;
    //定义了 grid 的排布，用来确保所有像素都能被线程覆盖
    dim3 numberOfBlocks(
        (cols + kCudaBlockSideLength - 1) / kCudaBlockSideLength,
        (rows + kCudaBlockSideLength - 1) / kCudaBlockSideLength);
    dim3 threadsPerBlock(kCudaBlockSideLength,
                         kCudaBlockSideLength);

    // 分配设备端内存
    double* Gx;//Gx 和 Gy用于存储图像梯度的数组
    cudaMalloc(&Gx, (cols * rows * sizeof(double)));      // x方向梯度
    double* Gy;
    cudaMalloc(&Gy, (cols * rows * sizeof(double)));      // y方向梯度
    double* modG;//存储梯度模值, 梯度模值是通过公式 sqrt(Gx^2 + Gy^2) 计算得到
    cudaMalloc(&modG, (cols * rows * sizeof(double)));  	// 总的梯度模值
    double* Ex;//这些数组用于存储检测到的边缘点的亚像素坐标
    cudaMalloc(&Ex, (cols * rows * sizeof(double)));      // edge_x
    double* Ey;
    cudaMalloc(&Ey, (cols * rows * sizeof(double)));      // edge_y
    int* next;//这些数组用于构建边缘点链。边缘检测通常要将检测到的边缘点连接成连续的曲线。
    cudaMalloc(&next, (cols * rows * sizeof(int)));     	// next point in chain
    int* prev;
    cudaMalloc(&prev, (cols * rows * sizeof(int)));     	// prev point in chain
    //
    uchar* img;//类型为uchar（无符号字符），每个字节存储一个像素的灰度值
    cudaMalloc(&img, (cols * rows * sizeof(uchar)));
    double* kernel;//用于存储高斯滤波器的系数
    cudaMalloc(&kernel, n * sizeof(double));
    double* tmp;//在复杂的图像处理算法中，临时存储区可避免多次内存分配
    cudaMalloc(&tmp, (cols * rows * sizeof(double)));
    uchar* gaussK;//高斯滤波结果
    cudaMalloc(&gaussK, (cols * rows * sizeof(uchar)));
    // cu_compute_edge_points
    double* tmpEx;//主机端临时存储,这两个是在CPU内存上分配的（使用malloc而非cudaMalloc）
    tmpEx = (double*)malloc(cols * rows * sizeof(double));
    double* tmpEy;
    tmpEy = (double*)malloc(cols * rows * sizeof(double));
    // 将 Ex 和 Ey 初始化为所有像素的非边缘点,将所有像素初始化为-1，表示默认状态下没有像素是边缘点
    for (int i = 0; i < cols * rows; i++) {
        tmpEx[i] = tmpEy[i] = -1.0;
    }
    cudaMemcpy(Ex, tmpEx, cols * rows * sizeof(double), cudaMemcpyHostToDevice);
    cudaMemcpy(Ey, tmpEy, cols * rows * sizeof(double), cudaMemcpyHostToDevice);
    // cu_chain_edge_points
    int* tmpNext;
    tmpNext = (int*)malloc(cols * rows * sizeof(int));
    int* tmpPrev;
    tmpPrev = (int*)malloc(cols * rows * sizeof(int));
    // Initialize next and prev as non linked
    for (int i = 0; i < cols * rows; i++) {
        tmpNext[i] = tmpPrev[i] = -1;
    }
    //执行的是从CPU（主机）内存到GPU（设备）内存的数据传输操作
    //next：目标地址之前通过cudaMalloc在GPU上分配的内存
    //tmpNext：源地址，是在CPU上分配并初始化的数组,cols * rows * sizeof(int)：要复制的字节数，即整个图像大小的整型数据
    //cudaMemcpyHostToDevice：指定复制方向，从主机(CPU)到设备(GPU)
    cudaMemcpy(next, tmpNext, cols * rows * sizeof(int), cudaMemcpyHostToDevice);
    cudaMemcpy(prev, tmpPrev, cols * rows * sizeof(int), cudaMemcpyHostToDevice);
    //cu_thresholds_with_hysteresis
    int* valid;//声明一个整型指针变量valid，用于在GPU上表示每个像素是否有效
    cudaMalloc(&valid, (cols * rows * sizeof(int)));//为其在GPU上分配足够存储整个图像所有像素状态的内存
    int* tmpValid;//在CPU端创建对应的临时变量tmpValid
    tmpValid = (int*)malloc(cols * rows * sizeof(int));//使用malloc在CPU内存上分配相同大小的空间
    for (int i = 0; i < cols * rows; i++) {//初始化tmpValid数组，将所有元素设置为FALSE
        tmpValid[i] = FALSE;
    }
    cudaMemcpy(valid, tmpValid, cols * rows * sizeof(int), cudaMemcpyHostToDevice);//将初始化后的tmpValid数组从CPU内存复制到GPU内存的valid变量
    // Data transfer image pixel to device图像数据传输
    cudaMemcpy(img, image, cols * rows * sizeof(uchar), cudaMemcpyHostToDevice);
    cudaMemcpy(gaussK, gauss, cols * rows * sizeof(uchar), cudaMemcpyHostToDevice);

    // 运行亚像素边缘检测核心 - CUDA 内核
    // 使用流确保内核在同一任务中
    cudaStream_t stream;//创建一个CUDA流(stream)，用于管理GPU上的任务执行顺序
    cudaStreamCreate(&stream);//流允许在GPU上组织一系列操作，确保它们按特定顺序执行
    // 通过流可以实现任务排队和并发执行，提高GPU利用率
    cudaEvent_t start, stop;//CUDA事件创建与计时开始：
    cudaEventCreate(&start);
    cudaEventCreate(&stop);
    cudaEventRecord(start);
    {
        const auto now = FindCircleClock::now();
        setupMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    // 根据sigma参数的值，它决定是直接计算梯度还是先应用高斯滤波再计算梯度
    if (sigma == 0.0) {//无高斯滤波的路径
        cu_compute_gradient << <numberOfBlocks, threadsPerBlock, 0, stream >> > (Gx, Gy, modG, img, cols, rows);
    }
    else {
        cu_gaussian_kernel << <1, 1 >> > (kernel, n, sigma, (double)offset);
        cudaDeviceSynchronize();
        cu_gaussian_filterX << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> > (img, cols, rows, kernel, tmp, offset, n, val);
        cudaDeviceSynchronize();
        cu_gaussian_filterY << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> > (gaussK, cols, rows, kernel, tmp, offset, n, val);
        cudaDeviceSynchronize();
        cu_compute_gradient << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> > (Gx, Gy, modG, gaussK, cols, rows);
    }
    cudaDeviceSynchronize();
    cu_compute_edge_points << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> > (Ex, Ey, modG, Gx, Gy, cols, rows);
    cudaDeviceSynchronize();
    {
        const auto now = FindCircleClock::now();
        gradientEdgeMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    //===== DEBUG: visualize edge points after cu_compute_edge_points =====
    if (options.saveDebugImages) {
        cudaMemcpy(tmpEx, Ex, rows * cols * sizeof(double), cudaMemcpyDeviceToHost);
        cudaMemcpy(tmpEy, Ey, rows * cols * sizeof(double), cudaMemcpyDeviceToHost);

        cv::Mat edgeMask(rows, cols, CV_8UC1, cv::Scalar(0));

        for (int y = 0; y < rows; ++y) {
            for (int x = 0; x < cols; ++x) {
                int idx = y * cols + x;
                if (tmpEx[idx] >= 0.0 && tmpEy[idx] >= 0.0) {
                    edgeMask.at<uchar>(y, x) = 255; // 正确：y, x
                }
            }
        }

        char filename[256];
        sprintf(filename, "debug_edge_points/edge_%05d.png", frame_id);
        cv::imwrite(filename, edgeMask);
        detailLog << "[DEBUG] Saved edge mask: " << filename << std::endl;
    }
    {
        const auto now = FindCircleClock::now();
        edgeDebugMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    cudaDeviceSynchronize();
    cu_chain_edge_points << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> >
        (next, prev, Ex, Ey, Gx, Gy, cols, rows);
    cudaDeviceSynchronize();
    cu_cut_edge_points << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> >
        (next, prev, Ex, Ey, Gx, Gy, cols, rows);
    cudaDeviceSynchronize();
    // 局部冲突消解只限制了入边/出边数量，未必保证两端互相承认。
    // 在双阈值沿链传播前，逐节点删除自己的非互反 next/prev。
    cu_filter_nonreciprocal_links << <numberOfBlocks, threadsPerBlock, 0, stream >> >
        (next, prev, cols, rows);
    cudaDeviceSynchronize();
    {
        const auto now = FindCircleClock::now();
        chainCutMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    // ===== DEBUG: chained edge mask right after cut =====
    if (options.saveDebugImages) {
        int Npix = rows * cols;
        int* dbgNext = (int*)malloc(Npix * sizeof(int));
        int* dbgPrev = (int*)malloc(Npix * sizeof(int));
        cudaMemcpy(dbgNext, next, Npix * sizeof(int), cudaMemcpyDeviceToHost);
        cudaMemcpy(dbgPrev, prev, Npix * sizeof(int), cudaMemcpyDeviceToHost);

        uchar* debugMask = (uchar*)malloc(Npix * sizeof(uchar));
        memset(debugMask, 0, Npix);

        for (int idx = 0; idx < Npix; ++idx) {
            if (dbgPrev[idx] >= 0 || dbgNext[idx] >= 0) {
                debugMask[idx] = 255;
            }
        }
        cv::Mat debugMaskImg(rows, cols, CV_8UC1, cv::Scalar(0));

        for (int y = 0; y < rows; ++y) {
            for (int x = 0; x < cols; ++x) {
                int idx = y * cols + x;
                debugMaskImg.at<uchar>(y, x) = debugMask[idx];
            }
        }

        char filename[256];
        sprintf(filename, "debug_chain_after_cut/chain_after_cut_%05d.png", frame_id);
        cv::imwrite(filename, debugMaskImg);
        detailLog << "[DEBUG] Saved chain after cut: " << filename << std::endl;

        free(debugMask);
        free(dbgNext);
        free(dbgPrev);
    }
    {
        const auto now = FindCircleClock::now();
        chainDebugMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    cudaDeviceSynchronize();
    cu_thresholds_with_hysteresis << <numberOfBlocks, threadsPerBlock, threadsPerBlock.x* threadsPerBlock.y * sizeof(uchar), stream >> > (next, prev, modG, cols, rows, th_high, th_low, valid);
    cudaDeviceSynchronize();
    {
        const auto now = FindCircleClock::now();
        hysteresisMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    // ===== OUTPUT: final valid chained edge mask =====
    if (options.saveDebugImages) {
        int Npix = rows * cols;
        int* dbgNext = (int*)malloc(Npix * sizeof(int));
        int* dbgPrev = (int*)malloc(Npix * sizeof(int));
        int* dbgValid = (int*)malloc(Npix * sizeof(int));
        cudaMemcpy(dbgNext, next, Npix * sizeof(int), cudaMemcpyDeviceToHost);
        cudaMemcpy(dbgPrev, prev, Npix * sizeof(int), cudaMemcpyDeviceToHost);
        cudaMemcpy(dbgValid, valid, Npix * sizeof(int), cudaMemcpyDeviceToHost);

        uchar* finalMask = (uchar*)malloc(Npix * sizeof(uchar));
        memset(finalMask, 0, Npix);

        for (int idx = 0; idx < Npix; ++idx) {
            if (dbgValid[idx] != FALSE &&
                (dbgPrev[idx] >= 0 || dbgNext[idx] >= 0)) {
                finalMask[idx] = 255;
            }
        }
        cv::Mat finalMaskImg(rows, cols, CV_8UC1, cv::Scalar(0));
        for (int y = 0; y < rows; ++y) {
            for (int x = 0; x < cols; ++x) {
                int idx = y * cols + x;
                finalMaskImg.at<uchar>(y, x) = finalMask[idx];
            }
        }

        char filename[256];
        sprintf(filename, "debug_chain_final/final_chain_%05d.png", frame_id);
        cv::imwrite(filename, finalMaskImg);
        detailLog << "[OUTPUT] Saved final edge mask: " << filename << std::endl;

        free(finalMask);
        free(dbgNext);
        free(dbgPrev);
        free(dbgValid);
    }
    {
        const auto now = FindCircleClock::now();
        finalDebugMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }
    cudaMemcpy(tmpEx, Ex, cols * rows * sizeof(double), cudaMemcpyDeviceToHost);
    cudaMemcpy(tmpEy, Ey, cols * rows * sizeof(double), cudaMemcpyDeviceToHost);
    cudaMemcpy(tmpNext, next, cols * rows * sizeof(int), cudaMemcpyDeviceToHost);
    cudaMemcpy(tmpPrev, prev, cols * rows * sizeof(int), cudaMemcpyDeviceToHost);
    cudaMemcpy(tmpValid, valid, cols * rows * sizeof(int), cudaMemcpyDeviceToHost);
    list_chained_edge_points(x, y, N, curve_limits, curve_closed, M,
                             tmpNext, tmpPrev, tmpValid, tmpEx, tmpEy,
                             cols, rows,
                             options.verboseLogs, options.parameters);
    {
        const auto now = FindCircleClock::now();
        exportMs = elapsedMilliseconds(stageStart, now);
        stageStart = now;
    }

    cudaEventRecord(stop);
    cudaEventSynchronize(stop);

    float duration = 0;
    cudaEventElapsedTime(&duration, start, stop);
    detailLog << "Elapsed time: " << duration << "ms\n";

    // Cleanup
    cudaFree(Gx);
    cudaFree(Gy);
    cudaFree(modG);
    cudaFree(Ex);
    cudaFree(Ey);
    cudaFree(next);
    cudaFree(prev);
    cudaFree(img);
    cudaFree(kernel);
    cudaFree(tmp);
    cudaFree(gaussK);
    cudaFree(valid);
    cudaEventDestroy(start);
    cudaEventDestroy(stop);
    cudaStreamDestroy(stream);
    free(tmpEx);
    free(tmpEy);
    free(tmpNext);
    free(tmpPrev);
    free(tmpValid);
    {
        const auto now = FindCircleClock::now();
        cleanupMs = elapsedMilliseconds(stageStart, now);
        std::cout << "[devernay_timing]"
                  << " mode=" << options.timingMode
                  << " frame=" << frame_id
                  << " image=" << cols << 'x' << rows
                  << " setupMs=" << setupMs
                  << " gradientEdgeMs=" << gradientEdgeMs
                  << " edgeDebugMs=" << edgeDebugMs
                  << " chainCutMs=" << chainCutMs
                  << " chainDebugMs=" << chainDebugMs
                  << " hysteresisMs=" << hysteresisMs
                  << " finalDebugMs=" << finalDebugMs
                  << " exportMs=" << exportMs
                  << " cleanupMs=" << cleanupMs
                  << " cudaEventMs=" << duration
                  << " totalMs="
                  << elapsedMilliseconds(devernayTotalStart, now)
                  << std::endl;
    }
}
void devernay(double** x, double** y, int* N, int** curve_limits,
              bool** curve_closed, int* M,
              uchar* image, uchar* gauss, int rows, int cols,
              double sigma, double th_high, double th_low)
{
    devernayImpl(x, y, N, curve_limits, curve_closed, M,
                 image, gauss, rows, cols, sigma, th_high, th_low,
                 kDeveloperTestRunOptions);
}

int findcircleImpl(cv::Mat img, double sigma, double th_h, double th_l,
                   std::vector<Point2D>& markers,
                   const FindCircleRunOptions& options)
{
    const auto findCircleTotalStart = FindCircleClock::now();
    std::ostream& detailLog = detailLogStream(options.verboseLogs);
    Mat oriImage, grayImage, dstImage;
    oriImage = img;

    // 只检查一次空图即可（去重）
    if (oriImage.empty()) {
        detailLog << "Image load error!" << std::endl;
        std::cout << "[findcircle_timing]"
                  << " mode=" << options.timingMode
                  << " result=EMPTY totalMs="
                  << elapsedMilliseconds(findCircleTotalStart,
                                         FindCircleClock::now())
                  << std::endl;
        return -1;
    }

    // 直接用原图，不需要srcImage
    grayImage = oriImage.clone();
    dstImage = grayImage;

    double* x;
    double* y;
    int* curve_limits;
    bool* curve_closed;
    int N, M;
    double S = sigma;
    double H = th_h;
    double L = th_l;

    const int imgHeight = dstImage.rows;
    const int imgWidth = dstImage.cols;
    uchar* pSrc = grayImage.data;
    uchar* pDst = dstImage.data;
    const auto inputPreparedAt = FindCircleClock::now();
    const double inputPrepareMs = elapsedMilliseconds(
        findCircleTotalStart, inputPreparedAt);

    const auto devernayStart = FindCircleClock::now();
    devernayImpl(&x, &y, &N, &curve_limits, &curve_closed, &M,
                 pSrc, pDst, imgHeight, imgWidth, S, H, L, options);
    const double devernayMs = elapsedMilliseconds(
        devernayStart, FindCircleClock::now());
    const int extractedContourCount = M;
    const int extractedPointCount = N;

    // CPU 后端分成两个独立阶段：
    // 1. 方向分类、碎弧重连，并在扁平化前删除最终仍为 UNKNOWN 的轮廓；
    // 2. 对剩余已知方向轮廓执行重心极角预筛、椭圆拟合和同心配对。
    std::vector<ArcDirection> curveDirections;
    const ArcProcessingStats arcStats = processArcContours(
        x, y, curve_limits, curve_closed, N, M,
        imgWidth, imgHeight, curveDirections, options);
    const auto fitEllipseStart = FindCircleClock::now();
    const int markerCount = fitellipseImpl(
        x, y, curve_limits,
        curveDirections.empty() ? nullptr : curveDirections.data(),
        curve_closed, markers, M, 0, 0, options);
    const double fitEllipseMs = elapsedMilliseconds(
        fitEllipseStart, FindCircleClock::now());

    const auto cleanupStart = FindCircleClock::now();
    free(x);
    free(y);
    free(curve_limits);
    free(curve_closed);
    const auto findCircleEnd = FindCircleClock::now();
    const double cleanupMs = elapsedMilliseconds(cleanupStart,
                                                  findCircleEnd);
    std::cout << "[findcircle_timing]"
              << " mode=" << options.timingMode
              << " image=" << imgWidth << 'x' << imgHeight
              << " extractedContours=" << extractedContourCount
              << " extractedPoints=" << extractedPointCount
              << " finalContours=" << M
              << " finalPoints=" << N
              << " markers=" << markerCount
              << " inputPrepareMs=" << inputPrepareMs
              << " devernayMs=" << devernayMs
              << " arcBuildMs=" << arcStats.buildMs
              << " arcDebugMs=" << arcStats.debugMs
              << " reconnectMs=" << arcStats.reconnectMs
              << " flattenMs=" << arcStats.flattenMs
              << " unknownFiltered=" << arcStats.filteredUnknownCount
              << " fitEllipseMs=" << fitEllipseMs
              << " cleanupMs=" << cleanupMs
              << " totalMs="
              << elapsedMilliseconds(findCircleTotalStart, findCircleEnd)
              << std::endl;
    return markerCount;
}

int findcircle(cv::Mat img, double sigma, double th_h, double th_l,
               std::vector<Point2D>& markers)
{
    return findcircleImpl(img, sigma, th_h, th_l, markers,
                          kOfflineRunOptions);
}

int findcircle_test(cv::Mat img, double sigma, double th_h, double th_l,
                    std::vector<Point2D>& markers)
{
    return findcircleImpl(img, sigma, th_h, th_l, markers,
                          kDeveloperTestRunOptions);
}


int findcircle(cv::Mat img, const FindCircleParameters& parameters, std::vector<Point2D>& markers)
{
    std::string error;
    if (!validateFindCircleParameters(parameters, &error)) throw std::invalid_argument(error);
    auto options = kOfflineRunOptions;
    options.parameters = parameters;
    return findcircleImpl(img, parameters.sigma, parameters.highThreshold, parameters.lowThreshold, markers, options);
}
int findcircle_test(cv::Mat img, const FindCircleParameters& parameters, std::vector<Point2D>& markers)
{
    std::string error;
    if (!validateFindCircleParameters(parameters, &error)) throw std::invalid_argument(error);
    auto options = kDeveloperTestRunOptions;
    options.parameters = parameters;
    return findcircleImpl(img, parameters.sigma, parameters.highThreshold, parameters.lowThreshold, markers, options);
}

#endif // FITELLIPSE_HOST_ONLY
