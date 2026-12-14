#include "VehicleMesh.h"

#include <QStringList>
#include <algorithm>
#include <assimp/Importer.hpp>
#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace cockpit {
namespace {

// For untextured vertices U is -1. Use the otherwise unused V component for
// the material role so both cockpit renderers keep the 12-float scene layout.
float surfaceRole(const QString &name) {
    // Keep these indices in sync with paint.mat and vehicle.vert. Zero is the
    // default for older scenes and third-party materials without named roles.
    static const QStringList roles{"osv_paint", "osv_glass", "osv_alloy", "osv_graphite",
                                   "osv_disc", "osv_lens", "osv_drl", "osv_tail", "osv_caliper"};
    // Dark fittings stay on the caliper, including screws beside the disc.
    return float(roles.indexOf(name == "osv_caliper_dark" ? QStringLiteral("osv_caliper") : name) + 1);
}

cv::Mat buildChassisDepth(const std::vector<float> &vertices, const std::vector<quint32> &indices,
                          const avm::VehicleGeometry &geometry) {
    // Rasterize the scaled lower shell and wheels, excluding the roof and
    // mirrors. Pad all four sides so even a bumper touching the texture
    // boundary has a finite distance to the outside.
    constexpr int density = 96;
    const int width = 4 * cvCeil(geometry.bodyWidthM * density / 4);
    const int height = cvCeil(geometry.length() * density);
    cv::Mat mask = cv::Mat::zeros(height + 2, width + 2, CV_8U);
    const cv::Rect interior(1, 1, width, height);
    const float sx = width / geometry.bodyWidthM, sy = height / geometry.length();
    constexpr int stride = VehicleMesh::FloatsPerVertex;
    std::vector<cv::Point> projected;
    projected.reserve(vertices.size() / stride);
    for (size_t i = 0; i < vertices.size(); i += stride)
        projected.emplace_back(cvRound((width + 1) * .5f + vertices[i + 1] * sx),
                               cvRound((height + 1) * .5f + vertices[i] * sy));
    const float cutoff = 2.2f * geometry.wheelRadiusM;
    for (size_t i = 0; i < indices.size(); i += 3) {
        const auto a = indices[i], b = indices[i + 1], c = indices[i + 2];
        if (std::min({vertices[a * stride + 2], vertices[b * stride + 2], vertices[c * stride + 2]}) > cutoff)
            continue;
        const cv::Point triangle[]{projected[a], projected[b], projected[c]};
        cv::fillConvexPoly(mask, triangle, 3, cv::Scalar(255));
    }
    // Some GLBs have an open floor between the sills. Fill enclosed holes
    // without taking a convex hull that would erase the bumper curvature.
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat(), {-1,-1}, 2);
    cv::rectangle(mask, cv::Rect(0, 0, mask.cols, mask.rows), cv::Scalar(0));
    cv::floodFill(mask, {0, 0}, cv::Scalar(128));
    mask = mask != 128;
    cv::Mat distance, depth;
    cv::distanceTransform(mask, distance, cv::DIST_L2, cv::DIST_MASK_5);
    distance(interior).convertTo(depth, CV_8U, 255. / density, -.5 * 255. / density);
    return depth;
}

} // namespace

VehicleMesh decodeVehicleMesh(const QByteArray &data, const avm::VehicleGeometry &geometry, bool nativeGeometry) {
    Assimp::Importer importer;
    importer.SetPropertyBool(AI_CONFIG_PP_PTV_KEEP_HIERARCHY, true);
    const auto *scene = importer.ReadFileFromMemory(
        data.constData(), data.size(),
        aiProcess_Triangulate | aiProcess_PreTransformVertices | aiProcess_GenSmoothNormals, "glb");
    if (!scene || !scene->HasMeshes())
        throw std::runtime_error(importer.GetErrorString());
    VehicleMesh mesh;
    auto &vertices = mesh.vertices;
    auto &indices = mesh.indices;
    aiVector3D lo(1e9f), hi(-1e9f);
    const QStringList wheelNames{"wheel_FL_mesh", "wheel_FR_mesh", "wheel_RL_mesh", "wheel_RR_mesh"};
    std::array<aiVector3D, 4> wheelMin, wheelMax;
    wheelMin.fill(lo);
    wheelMax.fill(hi);
    for (unsigned i = 0; i < scene->mNumMeshes; ++i) {
        const aiMesh &m = *scene->mMeshes[i];
        if (!m.HasNormals())
            throw std::runtime_error("Vehicle model must contain triangle meshes");
        const int wheel = wheelNames.indexOf(QString::fromUtf8(m.mName.C_Str()).section('-', 0, 0));
        aiColor4D color(.15f, .17f, .19f, 1);
        const auto *material = scene->mMaterials[m.mMaterialIndex];
        material->Get(AI_MATKEY_BASE_COLOR, color);
        const QString name = QString::fromUtf8(material->GetName().C_Str());
        if (name == "glass")
            color = aiColor4D(.055f, .09f, .105f, 1);
        aiString textureName;
        const bool textured =
            material->GetTexture(aiTextureType_BASE_COLOR, 0, &textureName) == AI_SUCCESS &&
            m.HasTextureCoords(0);
        const float role = surfaceRole(name);
        if (textured && mesh.baseColor.isNull()) {
            const aiTexture *embedded = scene->GetEmbeddedTexture(textureName.C_Str());
            if (!embedded || embedded->mHeight)
                throw std::runtime_error("Missing vehicle base-color texture");
            mesh.baseColor =
                QImage::fromData(reinterpret_cast<const uchar *>(embedded->pcData), embedded->mWidth)
                    .convertToFormat(QImage::Format_RGBA8888);
            if (mesh.baseColor.isNull())
                throw std::runtime_error("Invalid vehicle base-color texture");
        }
        const unsigned base = vertices.size() / VehicleMesh::FloatsPerVertex;
        for (unsigned j = 0; j < m.mNumVertices; ++j) {
            const auto &p = m.mVertices[j];
            const auto &n = m.mNormals[j];
            for (int k = 0; k < 3; ++k) {
                lo[k] = std::min(lo[k], p[k]);
                hi[k] = std::max(hi[k], p[k]);
                if (wheel >= 0 && (!nativeGeometry || name == "tire_rubber")) {
                    wheelMin[wheel][k] = std::min(wheelMin[wheel][k], p[k]);
                    wheelMax[wheel][k] = std::max(wheelMax[wheel][k], p[k]);
                }
            }
            const float u = textured ? m.mTextureCoords[0][j].x : -1.f;
            const float v = textured ? 1.f - m.mTextureCoords[0][j].y : role;
            vertices.insert(vertices.end(), {p.z, p.x, p.y, n.z, n.x, n.y, color.r, color.g, color.b, u,
                                             v, float(wheel)});
        }
        for (unsigned j = 0; j < m.mNumFaces; ++j) {
            const auto &f = m.mFaces[j];
            if (f.mNumIndices == 3)
                for (int k = 0; k < 3; ++k)
                    indices.push_back(base + f.mIndices[k]);
        }
    }
    if (indices.empty() || !(hi.z > lo.z && hi.x > lo.x && hi.y > lo.y))
        throw std::runtime_error("Invalid vehicle mesh bounds");
    // Map GLB +Z forward, +X left, +Y up into the calibrated body frame.
    const float halfLength = geometry.halfLength();
    const float sx = geometry.length() / (hi.z - lo.z);
    const float sy = geometry.bodyWidthM / (hi.x - lo.x);
    const float sz = std::min(sx, sy);
    const float centerY = (hi.x + lo.x) * .5f;
    std::array<aiVector3D, 4> hubs;
    bool articulated = true;
    for (int i = 0; i < 4; ++i) {
        hubs[i] = (wheelMin[i] + wheelMax[i]) * .5f;
        articulated &= wheelMax[i].y > wheelMin[i].y;
    }
    const float front = (hubs[0].z + hubs[1].z) * .5f;
    const float rear = (hubs[2].z + hubs[3].z) * .5f;
    articulated &= hi.z > front && front > rear && rear > lo.z;
    if (nativeGeometry) {
        // Wheel centres in the visual asset can differ from the nominal axles
        // used to integrate odometry. Preserve the original arches and overhangs.
        if (!articulated || std::abs(lo.y) > .001f || std::abs(hi.z - halfLength) > .001f ||
            std::abs(lo.z + halfLength) > .001f || std::abs(hi.x - geometry.halfWidth()) > .001f ||
            std::abs(lo.x + geometry.halfWidth()) > .001f)
            throw std::runtime_error("Native vehicle bounds or tyre groups do not match the calibrated profile");
        for (int i = 0; i < 4; ++i) {
            if (hubs[i].x * (i % 2 ? -1 : 1) <= 0 || hubs[i].y <= 0)
                throw std::runtime_error("Invalid native vehicle wheel orientation");
            mesh.wheelCenters[i] = {hubs[i].z, hubs[i].x, hubs[i].y};
        }
        mesh.chassisDepth = buildChassisDepth(vertices, indices, geometry);
        return mesh;
    }
    const float frontX = geometry.frontAxleX(), rearX = geometry.rearAxleX();
    if (articulated)
        for (int i = 0; i < 4; ++i)
            mesh.wheelCenters[i] = {i < 2 ? frontX : rearX, (hubs[i].x - centerY) * sy, float(geometry.wheelRadiusM)};

    for (size_t i = 0; i < vertices.size(); i += VehicleMesh::FloatsPerVertex) {
        const int wheel = int(vertices[i + 11]);
        const float x = vertices[i];
        float longitudinal = sx, vertical = sz;
        if (articulated && wheel >= 0) {
            // Preserve round tyres when the body width, wheelbase and overhangs change.
            const auto &hub = mesh.wheelCenters[wheel];
            vertical = longitudinal = 2 * geometry.wheelRadiusM / (wheelMax[wheel].y - wheelMin[wheel].y);
            vertices[i] = hub.x() + (x - hubs[wheel].z) * longitudinal;
            vertices[i + 2] = hub.z() + (vertices[i + 2] - hubs[wheel].y) * vertical;
        } else {
            if (!articulated) {
                vertices[i] = (x - lo.z) * sx - halfLength;
                vertices[i + 11] = -1;
            } else if (x < rear) {
                longitudinal = geometry.rearOverhangM / (rear - lo.z);
                vertices[i] = rearX + (x - rear) * longitudinal;
            } else if (x > front) {
                longitudinal = geometry.frontOverhangM / (hi.z - front);
                vertices[i] = frontX + (x - front) * longitudinal;
            } else {
                longitudinal = geometry.wheelbaseM / (front - rear);
                vertices[i] = rearX + (x - rear) * longitudinal;
            }
            vertices[i + 2] = (vertices[i + 2] - lo.y) * vertical;
        }
        vertices[i + 1] = (vertices[i + 1] - centerY) * sy;
        vertices[i + 3] /= longitudinal;
        vertices[i + 4] /= sy;
        vertices[i + 5] /= vertical;
    }
    mesh.chassisDepth = buildChassisDepth(vertices, indices, geometry);
    return mesh;
}

} // namespace cockpit
