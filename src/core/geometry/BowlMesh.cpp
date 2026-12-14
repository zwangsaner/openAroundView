// SPDX-License-Identifier: Apache-2.0
// Derived from src/Bowl/AVMBowlBuffer.cpp in Jack-long1996/TinyAroundViewMonitor.
// Modified for OpenSurroundView to store all rings in one contiguous vertex buffer.

#include "avm/geometry/BowlMesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace {

constexpr float kPi = 3.141592657932385f;
constexpr float kAxisEpsilon = 1e-9f;

constexpr float kFloorRadius = 4.0f;
constexpr float kWallRadius = 1.8666667f;
constexpr unsigned int kFloorRings = 30;
constexpr unsigned int kWallRings = 29;
constexpr unsigned int kRingCount = kFloorRings + kWallRings;

constexpr unsigned int kWidthSamples = 40;
constexpr unsigned int kLengthSamples = 40;
constexpr unsigned int kCornerSamples = 40;
constexpr unsigned int kFront = 0;
constexpr unsigned int kFrontRight = kFront + kWidthSamples;
constexpr unsigned int kRight = kFrontRight + kCornerSamples;
constexpr unsigned int kBackRight = kRight + kLengthSamples;
constexpr unsigned int kBack = kBackRight + kCornerSamples;
constexpr unsigned int kBackLeft = kBack + kWidthSamples;
constexpr unsigned int kLeft = kBackLeft + kCornerSamples;
constexpr unsigned int kFrontLeft = kLeft + kLengthSamples;
constexpr unsigned int kColumns = kFrontLeft + kCornerSamples;
constexpr unsigned int kFloatsPerRing = 3 * kColumns;

struct ColumnRange {
    unsigned int first;
    unsigned int count;
};

// Each corner shares its endpoints with the two adjacent straight sections.
constexpr std::array<ColumnRange, 8> kSectionColumns{{
    {kFront, kWidthSamples}, {kFrontRight - 1, kCornerSamples + 2},
    {kRight, kLengthSamples}, {kBackRight - 1, kCornerSamples + 2},
    {kBack, kWidthSamples}, {kBackLeft - 1, kCornerSamples + 2},
    {kLeft, kLengthSamples}, {kFrontLeft - 1, kCornerSamples + 2},
}};

void writeVertex(float* ring, unsigned int column, float x, float y, float z)
{
    float* point = ring + 3 * column;
    point[0] = x;
    point[1] = y;
    point[2] = z;
}

float ellipseYAt(double radiusX, double radiusY, double x)
{
    if (std::abs(radiusX - x) < kAxisEpsilon) {
        return 0.0f;
    }
    const float remainder = static_cast<float>(1.0 - x * x / (radiusX * radiusX));
    return static_cast<float>(std::sqrt(radiusY * radiusY * remainder));
}

void buildRingIndices(unsigned int ringCount, unsigned int pointsPerRing, bool closeRing,
                      std::vector<unsigned int>& indices)
{
    indices.clear();
    if (ringCount < 2 || pointsPerRing < 2) {
        return;
    }

    const unsigned int quadsPerRing = closeRing ? pointsPerRing : pointsPerRing - 1;
    indices.reserve(static_cast<std::size_t>(ringCount - 1) * quadsPerRing * 6);
    for (unsigned int ring = 1; ring < ringCount; ++ring) {
        const unsigned int outer = ring * pointsPerRing;
        const unsigned int inner = outer - pointsPerRing;
        for (unsigned int column = 0; column < quadsPerRing; ++column) {
            const unsigned int next = (column + 1) % pointsPerRing;
            // Both triangles are counterclockwise when viewed from above.
            indices.insert(indices.end(), {
                inner + column, outer + next, outer + column,
                inner + column, inner + next, outer + next,
            });
        }
    }
}

}

void BowlMesh::build(WallProfile profile, const avm::VehicleGeometry& vehicle)
{
    const float length = vehicle.length(), width = vehicle.bodyWidthM;
    std::array<float, kCornerSamples> cosines, sines;
    constexpr float angleStep = (kPi / 2.0f) / (kCornerSamples + 1);
    for (unsigned int j = 0; j < kCornerSamples; ++j) {
        const float angle = (j + 1) * angleStep;
        cosines[j] = std::cos(angle);
        sines[j] = std::sin(angle);
    }

    m_vertices.resize(kRingCount * kFloatsPerRing);
    for (unsigned int i = 0; i < kRingCount; ++i) {
        float radiusY = i * (kFloorRadius / kFloorRings);
        float radiusX = 1.5f * radiusY;
        float height = 0.0f;
        if (i >= kFloorRings) {
            const float t = float(i - kFloorRings) / (kWallRings - 1);
            const bool street = profile == WallProfile::ExtendedWall;
            const float remaining = 1.f - t;
            // Give the street wall more longitudinal run near its foot. This easing keeps
            // both ends of the wall in place and converges to the original slope at the rim.
            const float longitudinal = street ? t * (1.f + 2.f * remaining * remaining) : t;
            radiusX = 1.5f * kFloorRadius + (1.5f * kWallRadius + (street ? 3.8f : 0.f)) * longitudinal;
            radiusY = kFloorRadius + (kWallRadius + (street ? 8.0f : 0.f)) * t;
            const float rimHeight = 1.05f * kWallRadius * kWallRadius + (street ? 2.75f : 0.f);
            // A cubic rise meets the flat ground with zero slope and curvature.
            height = rimHeight * t * t * (profile == WallProfile::Quadratic ? 1.f : t);
        }
        float* ring = m_vertices.data() + i * kFloatsPerRing;

        for (unsigned int j = 0; j < kWidthSamples; ++j) {
            const float x = length / 2.0f + radiusX;
            const float y = width / 2.0f - j * width / (kWidthSamples - 1);
            writeVertex(ring, kFront + j, x, y, height);
            writeVertex(ring, kBack + j, -x, -y, height);
        }
        for (unsigned int j = 0; j < kLengthSamples; ++j) {
            const float x = length / 2.0f - j * length / (kLengthSamples - 1);
            const float y = width / 2.0f + radiusY;
            writeVertex(ring, kRight + j, x, -y, height);
            writeVertex(ring, kLeft + j, -x, y, height);
        }
        for (unsigned int j = 0; j < kCornerSamples; ++j) {
            const float frontOffset = radiusX * cosines[j];
            const float frontX = length / 2.0f + frontOffset;
            const float frontY = width / 2.0f + ellipseYAt(radiusX, radiusY, frontOffset);
            writeVertex(ring, kFrontRight + j, frontX, -frontY, height);
            writeVertex(ring, kBackLeft + j, -frontX, frontY, height);

            const float backOffset = radiusX * sines[j];
            const float backX = length / 2.0f + backOffset;
            const float backY = width / 2.0f + ellipseYAt(radiusX, radiusY, backOffset);
            writeVertex(ring, kBackRight + j, -backX, -backY, height);
            writeVertex(ring, kFrontLeft + j, backX, backY, height);
        }
    }
}

unsigned int BowlMesh::ringCount() const
{
    return static_cast<unsigned int>(m_vertices.size() / kFloatsPerRing);
}

unsigned int BowlMesh::pointsPerRing() const
{
    return kColumns;
}

unsigned int BowlMesh::firstWallRing() const
{
    return kFloorRings;
}

void BowlMesh::buildIndices(std::vector<unsigned int>& indices) const
{
    buildRingIndices(ringCount(), kColumns, true, indices);
}

void BowlMesh::copySectionVertices(Section section, std::vector<float>& points) const
{
    const auto range = kSectionColumns.at(static_cast<std::size_t>(section));
    const auto beforeSeam = std::min(range.count, kColumns - range.first);
    const auto afterSeam = range.count - beforeSeam;
    points.clear();
    points.reserve(m_vertices.size() / kFloatsPerRing * range.count * 3);
    for (auto ring = m_vertices.begin(); ring != m_vertices.end(); ring += kFloatsPerRing) {
        const auto first = ring + 3 * range.first;
        points.insert(points.end(), first, first + 3 * beforeSeam);
        if (afterSeam > 0) {
            points.insert(points.end(), ring, ring + 3 * afterSeam);
        }
    }
}

void BowlMesh::buildSectionIndices(Section section, std::vector<unsigned int>& indices) const
{
    const auto range = kSectionColumns.at(static_cast<std::size_t>(section));
    buildRingIndices(kRingCount, range.count, false, indices);
}
