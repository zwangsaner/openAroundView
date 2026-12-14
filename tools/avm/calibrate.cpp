// JSON worker for tools.avm.calibration. All translations and survey sigmas are in metres.
#include <array>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <cmath>
#include <iostream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>

#include "adapters/avm/RigCalibration.h"

namespace {
using Json = nlohmann::json;
using Lens = std::array<double, 9>; // fx fy cx cy d1 d2 d3 d4 xi
using Pose = std::array<double, 6>; // object to optical, rotation vector followed by t

template <size_t N>
std::array<double, N> numbers(const Json& a)
{
    if (!a.is_array() || a.size() != N)
        throw std::invalid_argument("Incorrect parameter count");
    auto result = a.get<std::array<double, N>>();
    for (double v : result)
        if (!std::isfinite(v))
            throw std::invalid_argument("Non-finite calibration input");
    return result;
}

struct Reprojection
{
    std::array<double, 5> point; // XYZuv
    bool mei;
    double sigma;

    template <class T>
    bool operator()(const T* k, const T* pose, const T* shift, T* error) const
    {
        T xyz[3] = {T(point[0]) + shift[0], T(point[1]) + shift[1], T(point[2])};
        T p[3];
        ceres::AngleAxisRotatePoint(pose, xyz, p);
        for (int i = 0; i < 3; ++i)
            p[i] += pose[i + 3];
        const T radius2 = p[0] * p[0] + p[1] * p[1];
        T x, y;
        if (mei) {
            const T depth = p[2] + k[8] * sqrt(radius2 + p[2] * p[2]);
            if (depth <= T(1e-8))
                return false;
            const T a = p[0] / depth, b = p[1] / depth, s = a * a + b * b;
            const T radial = T(1) + s * (k[4] + k[5] * s);
            x = a * radial + T(2) * k[6] * a * b + k[7] * (s + T(2) * a * a);
            y = b * radial + T(2) * k[7] * a * b + k[6] * (s + T(2) * b * b);
        } else if (radius2 < T(1e-18)) {
            if (p[2] <= T(0))
                return false;
            x = p[0] / p[2];
            y = p[1] / p[2];
        } else {
            const T r = sqrt(radius2), theta = atan2(r, p[2]), s = theta * theta;
            const T scale = theta / r * (T(1) + s * (k[4] + s * (k[5] + s * (k[6] + s * k[7]))));
            x = p[0] * scale;
            y = p[1] * scale;
        }
        error[0] = (x * k[0] + k[2] - T(point[3])) / T(sigma);
        error[1] = (y * k[1] + k[3] - T(point[4])) / T(sigma);
        return true;
    }
};

struct Survey
{
    double sigma;

    template <class T>
    bool operator()(const T* delta, T* e) const
    {
        e[0] = delta[0] / T(sigma);
        e[1] = delta[1] / T(sigma);
        return true;
    }
};

Json solve(const Json& job)
{
    const bool intrinsic = job.at("intrinsic");
    const double sigma = job.at("pixelSigma");
    if (!(sigma > 0))
        throw std::invalid_argument("Invalid pixel noise");
    std::vector<Lens> lenses;
    std::vector<Pose> poses;
    for (const auto& k : job.at("lenses"))
        lenses.push_back(numbers<9>(k));
    for (const auto& p : job.at("poses"))
        poses.push_back(numbers<6>(p));
    const auto noise = job.at("boardSigma").get<std::vector<double>>();
    std::vector<std::array<double, 2>> shifts(noise.size(), {0., 0.});
    ceres::Problem problem;
    for (size_t i = 0; i < shifts.size(); ++i) {
        auto* delta = shifts[i].data();
        if (noise[i] < 0)
            throw std::invalid_argument("Negative survey sigma");
        problem.AddParameterBlock(delta, 2);
        if (noise[i] == 0)
            problem.SetParameterBlockConstant(delta);
        else
            problem
                .AddResidualBlock(new ceres::AutoDiffCostFunction<Survey, 2, 2>(new Survey{noise[i]}), nullptr, delta);
    }
    for (const auto& view : job.at("views")) {
        const size_t c = view.at("lens");
        const bool mei = job.at("mei").at(c);
        double* k = lenses.at(c).data();
        double* pose = poses.at(view.at("pose").get<size_t>()).data();
        double* delta = shifts.at(view.at("board").get<size_t>()).data();
        for (const auto& pt : view.at("points")) {
            auto* cost =
                new ceres::AutoDiffCostFunction<Reprojection, 2, 9, 6, 2>(new Reprojection{numbers<5>(pt), mei, sigma});
            problem.AddResidualBlock(cost, new ceres::HuberLoss(2.0), k, pose, delta);
        }
    }
    for (size_t i = 0; i < lenses.size(); ++i) {
        auto* k = lenses[i].data();
        if (!problem.HasParameterBlock(k))
            throw std::invalid_argument("Missing lens observations");
        if (!intrinsic) {
            problem.SetParameterBlockConstant(k);
            continue;
        }
        const auto size = numbers<2>(job.at("imageSize"));
        for (int j = 0; j < 2; ++j) {
            problem.SetParameterLowerBound(k, j, 1.);
            problem.SetParameterUpperBound(k, j, 5. * size[0]);
            problem.SetParameterLowerBound(k, j + 2, 0.);
            problem.SetParameterUpperBound(k, j + 2, size[j] - 1.);
        }
        if (!job.at("mei").at(i).get<bool>())
            problem.SetManifold(k, new ceres::SubsetManifold(9, {8}));
        else {
            problem.SetParameterLowerBound(k, 8, 0.);
            problem.SetParameterUpperBound(k, 8, 3.);
        }
    }
    for (auto& pose : poses)
        if (!problem.HasParameterBlock(pose.data()))
            throw std::invalid_argument("Missing pose observations");
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;
    options.max_num_iterations = 500;
    options.function_tolerance = 1e-8;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable() || summary.termination_type != ceres::CONVERGENCE)
        throw std::runtime_error(summary.BriefReport());
    return {{"lenses", lenses}, {"poses", poses}, {"boardShiftM", shifts}, {"iterations", summary.iterations.size()}};
}
} // namespace

int main(int argc, char** argv)
{
    try {
        if (argc == 2 && std::string(argv[1]) == "--check-rig") {
            avm::readRig(std::string(std::istreambuf_iterator<char>(std::cin), {}), true);
            return 0;
        }
        if (argc != 1)
            throw std::invalid_argument("Use python3 -m tools.avm.calibration --help");
        std::cout << solve(Json::parse(std::cin)).dump() << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Calibration failed: " << e.what() << '\n';
        return 1;
    }
}
