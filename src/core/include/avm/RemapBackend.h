#pragma once

#include <array>
#include <memory>
#include <opencv2/core.hpp>

namespace avm {
// One reusable bilinear projection with a black border. Both BGR8 images
// can be strided ROIs. Complete all writes before returning. On failure the
// caller replaces the entire output with the CPU result and drops the plan.
class RemapPlan {
  public:
    // A failed hardware plan is retired for this view and the full ROI is recomputed.
    static void execute(std::unique_ptr<RemapPlan> &plan, const cv::Mat &source, cv::Mat destination,
                        const cv::Mat &coordinates, const cv::Mat &fractions);
    virtual ~RemapPlan() = default;
    virtual bool apply(const cv::Mat &source, cv::Mat destination) = 0;
};

// Inject once per capture session. Maps are borrowed for prepare() only,
// in OpenCV's CV_16SC2 / CV_16UC1 fixed-point format. Return an empty plan
// for unsupported sizes. Preparation and execution are serialized by the caller.
class RemapBackend {
  public:
    virtual ~RemapBackend() = default;
    // An optional synchronous batch lets a device queue independent cameras.
    // Each destination starts as a caller-owned ROI. A successful batch may
    // instead return a same-sized borrowed view valid until the next backend call.
    // On failure leave the headers intact for individual plans and CPU fallback.
    virtual bool applyGroup(const std::array<std::unique_ptr<RemapPlan>, 4> &,
                            const std::array<cv::Mat, 4> &, std::array<cv::Mat, 4> &) { return false; }
    virtual std::unique_ptr<RemapPlan> prepare(cv::Size source, const cv::Mat &coordinates,
                                               const cv::Mat &fractions) = 0;
};
} // namespace avm
