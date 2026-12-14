// SPDX-License-Identifier: Apache-2.0
// Derived from src/Bowl/AVMBowlBuffer.h in Jack-long1996/TinyAroundViewMonitor.
// Modified for OpenSurroundView to support configurable vehicle geometry and wall profiles.

#pragma once

#include "VehicleGeometry.h"
#include <vector>

class BowlMesh
{
public:
    enum class Section { Front, FrontRight, Right, BackRight, Back, BackLeft, Left, FrontLeft };
    enum class WallProfile { Quadratic, RaisedTransition, ExtendedWall };

    void build(WallProfile profile = WallProfile::RaisedTransition, const avm::VehicleGeometry& vehicle = {});

    const std::vector<float>& vertices() const { return m_vertices; }
    unsigned int ringCount() const;
    unsigned int pointsPerRing() const;
    unsigned int firstWallRing() const;
    void buildIndices(std::vector<unsigned int>& indices) const;

    void copySectionVertices(Section section, std::vector<float>& points) const;
    void buildSectionIndices(Section section, std::vector<unsigned int>& indices) const;

private:
    std::vector<float> m_vertices;
};
