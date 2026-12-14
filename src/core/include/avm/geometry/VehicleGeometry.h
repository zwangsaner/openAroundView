#pragma once
#include <array>
#include <vector>

namespace avm {

// Per-profile ground coordinates. Keep these types independent of OpenCV and Qt.
struct BirdGrid {
    int width = 384, height = 512;
    float pixelsPerMetre = 38.f;
    bool operator==(const BirdGrid &b) const {
        return width == b.width && height == b.height && pixelsPerMetre == b.pixelsPerMetre;
    }
};

struct GroundPolicy {
    double nearSideM = .60, nearEndM = 1.25;
    double sideShadowM = .38, bumperShadowM = .85;
    float mountInsetM = .12f, edgeFeatherPx = 24.f;
    bool operator==(const GroundPolicy &b) const {
        return nearSideM == b.nearSideM && nearEndM == b.nearEndM && sideShadowM == b.sideShadowM &&
               bumperShadowM == b.bumperShadowM && mountInsetM == b.mountInsetM && edgeFeatherPx == b.edgeFeatherPx;
    }
};

struct VehicleGeometry {
    double wheelbaseM = 2.703;
    double bodyWidthM = 2.25;
    double frontOverhangM = 1.1235;
    double rearOverhangM = 1.1235;
    double wheelRadiusM = .34;

    BirdGrid grid;
    GroundPolicy ground;
    // Simple polygon in vehicle metres (forward, left). Empty selects the body rectangle.
    using Point = std::array<double, 2>;
    std::vector<Point> outlineM;

    // The calibrated origin is halfway between the front and rear bumpers, at ground level.
    double length() const { return frontOverhangM + wheelbaseM + rearOverhangM; }
    double halfLength() const { return length() * .5; }
    double halfWidth() const { return bodyWidthM * .5; }
    double rearAxleX() const { return rearOverhangM - halfLength(); }
    double frontAxleX() const { return halfLength() - frontOverhangM; }
};

} // namespace avm
