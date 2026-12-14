#include "MarkingCalibration.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>

namespace avm {
namespace calibration {
namespace {
constexpr double radToDeg = 180 / CV_PI;
constexpr double minBaseline = 1.7;

struct Sample
{
    double x, y, width;
};

struct Line
{
    double slope = 0, intercept = 0, width = 0, widthSlope = 0;
    double symmetricGradient = std::numeric_limits<double>::quiet_NaN();
    double start = 0, end = 0, median = 0, p95 = 0;

    double at(double x) const
    {
        return intercept + slope * x;
    }

    double span() const
    {
        return end - start;
    }
};

// Find both sides of a painted band. Threshold each edge relative to its
// own background so that a shadow across the marking does not move its centre.
double crossing(const uchar* row, int position, double level, int sign)
{
    for (int k = position - 5; k < position + 5; ++k)
        if ((row[k] - level) * sign <= 0 && (row[k + 1] - level) * sign > 0)
            return k + (level - row[k]) / (row[k + 1] - row[k]);
    return position;
}

void bands(const uchar* row, int length, double x, double y0, double dy, std::vector<Sample>& samples)
{
    int rise = -1;
    for (int k = 9; k < length - 9; ++k) {
        const int delta = row[k + 2] - row[k - 2];
        if (std::abs(delta) < 10 || std::abs(delta) < std::abs(row[k + 1] - row[k - 3])
            || std::abs(delta) <= std::abs(row[k + 3] - row[k - 1]))
            continue;
        if (delta > 0) {
            rise = k;
            continue;
        }
        const int a = rise;
        rise = -1;
        if (a < 0 || k - a < 6 || k - a > 75)
            continue;
        const double near = (row[a - 8] + row[a - 7] + row[a - 6]) / 3.;
        const double far = (row[k + 6] + row[k + 7] + row[k + 8]) / 3.;
        const int mid = (a + k) / 2;
        const double paint = (row[mid - 1] + row[mid] + row[mid + 1]) / 3.;
        if (std::min(near, far) < 25 || paint - std::max(near, far) < 17)
            continue;
        const double u = crossing(row, a, (near + paint) / 2, 1);
        const double v = crossing(row, k, (far + paint) / 2, -1);
        samples.push_back({x, y0 + (u + v) * .5 * dy, (v - u) * std::abs(dy)});
    }
}

bool supports(const Sample& p, const Line& line, double tolerance)
{
    return std::abs(p.y - line.at(p.x)) < tolerance && std::abs(p.width - line.width) < .08;
}

// Deterministic, bounded two-point hypotheses followed by least squares
// on the inliers. Both stroke centre and width are fitted along the road.
bool fitLine(const std::vector<Sample>& samples, Line& best)
{
    unsigned consensus = 0;
    const size_t stride = std::max<size_t>(1, samples.size() / 28);
    for (size_t i = 0; i < samples.size(); i += stride)
        for (size_t j = i + stride; j < samples.size(); j += stride) {
            const auto &a = samples[i], &b = samples[j];
            if (std::abs(a.x - b.x) < minBaseline || std::abs(a.width - b.width) > .08)
                continue;
            Line line;
            line.slope = (b.y - a.y) / (b.x - a.x);
            if (std::abs(line.slope) > .09)
                continue;
            line.intercept = a.y - line.slope * a.x;
            line.width = (a.width + b.width) * .5;
            unsigned count = 0;
            for (const auto& p : samples)
                count += supports(p, line, .025);
            if (count > consensus) {
                best = line;
                consensus = count;
            }
        }
    if (consensus < 22)
        return false;
    for (int pass = 0; pass < 3; ++pass) {
        double n = 0, x = 0, xx = 0, y = 0, xy = 0, w = 0, xw = 0;
        best.start = 1.e6;
        best.end = -1.e6;
        for (const auto& p : samples) {
            if (!supports(p, best, pass ? .020 : .025))
                continue;
            ++n;
            x += p.x;
            xx += p.x * p.x;
            y += p.y;
            xy += p.x * p.y;
            w += p.width;
            xw += p.x * p.width;
            best.start = std::min(best.start, p.x);
            best.end = std::max(best.end, p.x);
        }
        const double det = n * xx - x * x;
        if (n < 22 || det < 1.e-6)
            return false;
        best.slope = (n * xy - x * y) / det;
        best.intercept = (y - best.slope * x) / n;
        best.width = w / n;
        best.widthSlope = (n * xw - x * w) / det;
    }
    return true;
}

// A flank strip is centred at the optical centre's longitudinal coordinate.
// For perspective scaling w(x) = w0/(1-g*x), the normalized difference of
// widths at +/-x is g*x. Equal weight per pair avoids the high leverage of
// distant, poorly resolved edges in a least-squares width fit.
void symmetricWidth(const std::vector<Sample>& samples, double x0, double dx, int rows, Line& line)
{
    std::vector<double> width(rows);
    for (const auto& p : samples) {
        if (supports(p, line, .020)) {
            auto& w = width[cvRound((p.x - x0) / dx)];
            w = w == 0 ? p.width : -1; // ambiguous row
        }
    }
    int count = 0;
    double sum = 0, reach = 0;
    for (int r = 0; r < rows / 2; ++r) {
        const double a = width[r], b = width[rows - 1 - r];
        const double distance = (rows - 1 - 2 * r) * dx * .5;
        if (a <= 0 || b <= 0 || 2 * distance < minBaseline)
            continue;
        sum += (b - a) / ((a + b) * distance);
        reach = std::max(reach, distance);
        ++count;
    }
    if (reach >= 4.5 && count >= rows / 4)
        line.symmetricGradient = sum / count;
}

std::vector<Line>
detect(const cv::Mat& gray, const cv::Mat& map, double x0, double y0, double dx, double dy, bool flank)
{
    cv::Mat strip;
    cv::remap(gray, strip, map, {}, cv::INTER_LINEAR);
    cv::GaussianBlur(strip, strip, {5, 3}, 0);
    std::vector<Sample> samples;
    for (int k = 0; k < strip.rows; ++k)
        bands(strip.ptr<uchar>(k), strip.cols, x0 + dx * k, y0, dy, samples);
    std::vector<Line> lines;
    if (samples.size() > size_t(4 * strip.rows))
        return lines;
    for (int i = 0; i < 5 && samples.size() >= 22; ++i) {
        Line line;
        if (!fitLine(samples, line))
            break;
        if (flank)
            symmetricWidth(samples, x0, dx, strip.rows, line);
        std::vector<double> error;
        samples.erase(
            std::remove_if(
                samples.begin(),
                samples.end(),
                [&](const Sample& p) {
                    if (!supports(p, line, .045))
                        return false;
                    error.push_back(std::abs(p.y - line.at(p.x)) * 1000);
                    return true;
                }
            ),
            samples.end()
        );
        if (line.span() < 2.15 || error.size() < 22 || error.size() * std::abs(dx) < .5 * line.span())
            continue;
        std::sort(error.begin(), error.end());
        line.median = error[error.size() / 2];
        line.p95 = error[size_t(std::ceil(.95 * error.size())) - 1];
        if (line.median <= 12 && line.p95 <= 30)
            lines.push_back(line);
    }
    return lines;
}

constexpr double maxOffset = .19, maxWidthDiff = .055, minOverlap = 1.65, wideStroke = .30;

// Pair only co-visible strokes with compatible widths and positions. The
// offsets are nuisance variables (paint thickness, height and local grade).
bool associate(const std::vector<Line>& longitudinal, const std::vector<Line>& side, Line& end, Line& flank)
{
    double best = 0;
    for (const auto& a : longitudinal)
        for (const auto& b : side) {
            const double start = std::max(a.start, b.start), stop = std::min(a.end, b.end);
            const double distance = std::abs(a.at((start + stop) * .5) - b.at((start + stop) * .5));
            if (stop - start < minOverlap || distance > maxOffset || std::abs(a.width - b.width) > maxWidthDiff)
                continue;
            const double score = (stop - start) / (1 + distance + std::abs(a.width - b.width));
            if (score > best) {
                best = score;
                end = a;
                flank = b;
            }
        }
    return best > 0;
}

// A stripe by itself cannot separate pitch from yaw. For the end cameras,
// interpolate the two bearings at the camera centre. For a flank use the
// separation of parallels or a width measurement. Narrow strokes need a
// longer baseline on both sides of the camera to resolve a width gradient.
bool orientation(int i, const cv::Vec3d& center, const Line& a, const Line& b, MarkingObservation& out)
{
    const double separation = b.at(center[0]) - a.at(center[0]);
    double slope = .5 * (a.slope + b.slope);
    double tilt;
    double pairedTilt = std::numeric_limits<double>::quiet_NaN();
    if (i == Front || i == Rear) {
        if (std::abs(separation) < 2)
            return false;
        const double gradient = (b.slope - a.slope) / separation;
        slope = a.slope + gradient * (center[1] - a.at(center[0]));
        tilt = gradient * center[2];
    } else if (std::abs(separation) > .45) {
        tilt = (b.slope - a.slope) * center[2] / separation;
    } else {
        const auto& line = a.width > b.width ? a : b;
        if (line.width < wideStroke && (center[0] - line.start < 4.5 || line.end - center[0] < 4.5))
            return false;
        if (line.width < .05)
            return false;
        tilt = line.widthSlope * center[2] / line.width;
        if (!out.sees((i + 2) % 4))
            pairedTilt = line.symmetricGradient * center[2];
    }
    out.bearing[i] = std::atan(slope) * radToDeg;
    out.tilt[i] = std::atan(tilt) * radToDeg;
    if (i == Left || i == Right) {
        // A perspective scale change contributes (y - cy) * d(log width)/dx
        // to the measured slope. A distant stripe can mimic a large yaw even
        // with very little pitch. Use this estimate only to veto an update.
        const double offset = .5 * (a.at(center[0]) + b.at(center[0])) - center[1];
        const auto bias = [&](double t) {
            return out.bearing[i] - std::atan(slope - t * offset / center[2]) * radToDeg;
        };
        out.pitchBias[i] = bias(tilt);
        // Retain the original tilt veto. Use paired widths for the apparent
        // yaw only when the two estimators agree within the spread limit.
        if (std::isfinite(pairedTilt)) {
            const double measured = bias(pairedTilt);
            if (std::abs(out.pitchBias[i] - measured) > .20)
                return false;
            out.pitchBias[i] = measured;
        }
    }
    out.medianMm = std::max({out.medianMm, a.median, b.median});
    out.p95Mm = std::max({out.p95Mm, a.p95, b.p95});
    return std::abs(out.bearing[i]) < 4;
}

// Different viewing directions have different sampling biases. Estimate
// d(slope)/d(pixel) from the actual fisheye map along the fitted stroke.
// Invert its local Jacobian, then differentiate the fitted regression.
double samplingDerivative(const cv::Mat& map, double x0, double y0, double dx, double dy, const Line& line)
{
    double n = 0, sx = 0, sy = 0, xx = 0, xy = 0;
    for (int r = 1; r + 1 < map.rows; ++r) {
        const double x = x0 + dx * r;
        if (x < line.start || x > line.end)
            continue;
        const int c = cvRound((line.at(x) - y0) / dy);
        if (c < 1 || c + 1 >= map.cols)
            continue;
        const auto u = (map.at<cv::Point2f>(r + 1, c) - map.at<cv::Point2f>(r - 1, c)) * (.5 / dx);
        const auto v = (map.at<cv::Point2f>(r, c + 1) - map.at<cv::Point2f>(r, c - 1)) * (.5 / dy);
        const double det = u.cross(v);
        if (std::abs(det) < 1.)
            continue;
        const double shift = (u.x - u.y - line.slope * (v.y - v.x)) / det;
        ++n;
        sx += x;
        sy += shift;
        xx += x * x;
        xy += x * shift;
    }
    return n >= 22 && n * xx > sx * sx ? (n * xy - sx * sy) / (n * xx - sx * sx) : 0;
}

// Quantised conditional medians compensate a global exposure change, including
// clipping. A frozen image still has a predictable response in every bin.
bool hasMotion(const cv::Mat& a, const cv::Mat& b)
{
    unsigned histogram[64][64] = {};
    for (int y = 0; y < a.rows; ++y) {
        const auto *u = a.ptr<uchar>(y), *v = b.ptr<uchar>(y);
        for (int x = 0; x < a.cols; ++x)
            ++histogram[u[x] >> 2][v[x] >> 2];
    }
    unsigned changed = 0;
    for (const auto& row : histogram) {
        unsigned count = 0;
        for (unsigned bin : row)
            count += bin;
        if (!count)
            continue;
        int mid = 0;
        for (unsigned n = row[0]; 2 * n < count;)
            n += row[++mid];
        for (int j = 0; j < 64; ++j)
            if (std::abs(j - mid) > 4)
                changed += row[j];
    }
    return changed >= 16;
}
} // namespace

MarkingCalibration::MarkingCalibration(const Rig& rig, const VehicleGeometry& vehicle)
{
    // Front right/left, right flank, rear right/left, left flank.
    const int cameras[] = {Front, Front, Right, Rear, Rear, Left};
    for (int i = 0; i < 6; ++i) {
        auto& strip = strips[i];
        strip.camera = cameras[i];
        const auto& lens = rig[strip.camera];
        centers[strip.camera] = lens.origin;
        const bool flank = strip.camera == Left || strip.camera == Right;
        const int sign = i == 1 || i == 4 || i == 5 ? 1 : -1;
        strip.dx = strip.camera == Rear ? -.06 : .06;
        strip.dy = sign * .01;
        strip.x0 = flank ? lens.origin[0] - 6. : (strip.camera == Rear ? -1 : 1) * (vehicle.halfLength() + .075);
        strip.y0 = sign * (vehicle.halfWidth() + .025);
        strip.map.create(flank ? 201 : 75, 250, CV_32FC2);
        for (int r = 0; r < strip.map.rows; ++r) {
            auto* row = strip.map.ptr<cv::Point2f>(r);
            for (int c = 0; c < strip.map.cols; ++c) {
                const cv::Vec3f p(float(strip.x0 + r * strip.dx), float(strip.y0 + c * strip.dy), 0);
                if (!lens.pixel(p - lens.origin, row[c]))
                    row[c] = {-1, -1};
            }
        }
    }
}

bool MarkingCalibration::measure(const Frames& gray, MarkingObservation& out) const
{
    out = {};
    std::array<std::vector<Line>, 6> lines;
    out.visible = 15;
    for (int i = 0; i < 6; ++i) {
        const auto& s = strips[i];
        lines[i] = detect(gray[s.camera], s.map, s.x0, s.y0, s.dx, s.dy, s.camera == Left || s.camera == Right);
        if (lines[i].empty())
            out.visible &= ~(1u << s.camera);
    }
    // Missing paint is allowed in one view. A blank or frozen camera is
    // never allowed, including the one not contributing a bearing.
    const unsigned missing = 15 ^ out.visible;
    if (missing & (missing - 1))
        return false;
    for (int i = 0; i < 4; ++i) {
        cv::resize(gray[i], out.signatures[i], {160, 96}, 0, 0, cv::INTER_LINEAR);
        if (!out.sees(i)) {
            double lo, hi;
            cv::minMaxLoc(out.signatures[i], &lo, &hi);
            if (hi - lo < 10)
                return false;
        }
    }

    std::array<Line, 4> a, b;
    const auto pair = [&](int seam, int p, int q, Line& end, Line& flank) {
        if (!out.sees(strips[p].camera)) {
            // A lone strip cannot provide an end-camera bearing. It can
            // still contradict a neighbour even though it gets no vote.
            return lines[p].empty() || associate(lines[p], lines[q], end, flank);
        }
        if (!out.sees(strips[q].camera)) {
            // The end camera still needs two independently fitted strokes.
            // Do not invent a correspondence with the missing flank.
            end = *std::max_element(lines[p].begin(), lines[p].end(), [](const Line& l, const Line& r) {
                return l.span() < r.span();
            });
            for (const auto& l : lines[p])
                if (l.span() >= .8 * end.span() && std::abs(l.slope - end.slope) > .0035)
                    return false;
            return true;
        }
        // Contradictory visible neighbours must veto the frame.
        if (!associate(lines[p], lines[q], end, flank))
            return false;
        out.paired |= 1u << seam;
        out.flank[seam] = {flank.at(centers[strips[q].camera][0]), flank.width};
        return true;
    };
    if (!pair(0, 0, 2, a[Front], a[Right]) || !pair(3, 1, 5, b[Front], a[Left]) || !pair(1, 3, 2, a[Rear], b[Right])
        || !pair(2, 4, 5, b[Rear], b[Left]))
        return false;
    for (int i = 0; i < 4; ++i) {
        if (!out.sees(i))
            continue;
        if ((i == Left || i == Right) && (!out.sees(Front) || !out.sees(Rear))) {
            const bool front = !out.sees(Front);
            const Line& seen = front ? b[i] : a[i];
            if (orientation(i, centers[i], seen, seen, out))
                continue;
            // The paired narrow stroke alone cannot disambiguate pitch.
            // Look for a parallel, broad stroke in the other end's footprint.
            // Prefer a collinear continuation. Reject ambiguous alternatives.
            const auto& strip = strips[front ? 0 : 3];
            const double stop = strip.x0 + (strip.map.rows - 1) * strip.dx;
            const double x = centers[i][0];
            const Line* best = nullptr;
            double nearest = std::numeric_limits<double>::infinity(), runnerUp = nearest;
            for (const auto& l : lines[i == Right ? 2 : 5]) {
                const double overlap =
                    std::min(l.end, std::max(strip.x0, stop)) - std::max(l.start, std::min(strip.x0, stop));
                if (overlap < minOverlap || l.width < wideStroke || std::abs(l.slope - seen.slope) > .0035)
                    continue;
                const double offset = std::abs(l.at(x) - seen.at(x));
                if (offset < nearest) {
                    best = &l;
                    runnerUp = nearest;
                    nearest = offset;
                } else
                    runnerUp = std::min(runnerUp, offset);
            }
            if (!best || runnerUp - nearest <= 2 * maxOffset)
                return false;
            (front ? a[i] : b[i]) = *best;
            const int seam = i == Right ? (front ? 0 : 1) : (front ? 3 : 2);
            out.flank[seam] = {best->at(x), best->width};
        }
        if (!orientation(i, centers[i], a[i], b[i], out))
            return false;
    }
    out.parallelBearing = out.bearing;
    if (missing) {
        for (int i : {Front, Rear}) {
            if (!out.sees(i))
                continue;
            const auto derivative = [&](int id, const Line& l) {
                const auto& s = strips[id];
                return samplingDerivative(s.map, s.x0, s.y0, s.dx, s.dy, l);
            };
            const double da = derivative(i == Front ? 0 : 3, a[i]);
            const double db = derivative(i == Front ? 1 : 4, b[i]);
            if (std::abs(da - db) < 1.e-6 || da * db >= 0)
                continue;
            // Make both lines parallel. Never change K, and retain raw
            // bearings and tilt for independent rejection checks.
            const double pixels = (a[i].slope - b[i].slope) / (da - db);
            const double value = std::atan(a[i].slope - pixels * da) * radToDeg;
            if (std::abs(pixels) <= 2 && std::abs(value - out.bearing[i]) <= .14)
                out.parallelBearing[i] = value;
        }
    }
    return true;
}

bool MarkingObservation::corroborated(const std::vector<MarkingObservation>& observations, size_t begin) const
{
    for (int i = 0; i < 4; ++i) {
        if ((paired & (1u << i)) || !flank[i][1])
            continue;
        bool found = false;
        for (size_t k = begin; k < observations.size(); ++k) {
            const auto& o = observations[k];
            if ((o.paired & (1u << i)) && std::abs(flank[i][0] - o.flank[i][0]) <= maxOffset
                && std::abs(flank[i][1] - o.flank[i][1]) <= maxWidthDiff) {
                found = true;
                break;
            }
        }
        if (!found)
            return false;
    }
    return true;
}

bool MarkingCalibration::independent(const Frames& current, const Frames& previous)
{
    for (int i = 0; i < 4; ++i)
        if (!hasMotion(current[i], previous[i]) || !hasMotion(previous[i], current[i]))
            return false;
    return true;
}
} // namespace calibration
} // namespace avm
