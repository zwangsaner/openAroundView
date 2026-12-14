// Stream the Melbourne CloudCompare OBJ format and retain triangles near a road.
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace {
using Point = std::array<float, 3>;
using UV = std::array<float, 2>;

struct Face {
    std::array<std::uint32_t, 3> indices;
    std::uint32_t material;
    std::array<UV, 3> uv;
};
static_assert(sizeof(Face) == 40, "Unexpected face layout");

template <typename T>
T number(const char*& cursor, const char* end)
{
    while (cursor < end && (*cursor == ' ' || *cursor == '\t')) {
        ++cursor;
    }
    T value{};
    const auto result = std::from_chars(cursor, end, value);
    if (result.ec != std::errc{}) {
        throw std::runtime_error("Invalid numeric field in OBJ");
    }
    cursor = result.ptr;
    return value;
}

bool overlaps(const Face& face, const std::vector<UV>& corridor, float length, float margin)
{
    const auto& a = corridor[face.indices[0]];
    const auto& b = corridor[face.indices[1]];
    const auto& c = corridor[face.indices[2]];
    return std::min({a[0], b[0], c[0]}) <= length + margin
        && std::max({a[0], b[0], c[0]}) >= -margin
        && std::min({a[1], b[1], c[1]}) <= margin
        && std::max({a[1], b[1], c[1]}) >= -margin;
}

template <typename T>
void write(const T* data, std::size_t count)
{
    std::cout.write(reinterpret_cast<const char*>(data), count * sizeof(T));
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        if (argc != 8) {
            throw std::runtime_error("usage: crop_photomesh originX originY startX startY endX endY margin");
        }
        const double originX = std::stod(argv[1]);
        const double originY = std::stod(argv[2]);
        const double startX = std::stod(argv[3]);
        const double startY = std::stod(argv[4]);
        const double dx = std::stod(argv[5]) - startX;
        const double dy = std::stod(argv[6]) - startY;
        const double length = std::hypot(dx, dy);
        const double margin = std::stod(argv[7]);

        std::ios_base::sync_with_stdio(false);
        std::cin.tie(nullptr);
        std::vector<Point> positions;
        std::vector<UV> corridor;
        std::vector<UV> texcoords;
        std::vector<Face> faces;
        std::vector<std::string> materials;
        std::unordered_map<std::string, std::uint32_t> materialIds;
        std::uint32_t material = 0;

        std::string line;
        while (std::getline(std::cin, line)) {
            const char* const end = line.data() + line.size();
            if (line.rfind("v ", 0) == 0) {
                const char* cursor = line.data() + 2;
                const double x = number<double>(cursor, end);
                const double y = number<double>(cursor, end);
                const float z = number<float>(cursor, end);
                positions.push_back({float(x - originX), float(y - originY), z});
                const double east = x - startX;
                const double north = y - startY;
                corridor.push_back({float((east * dx + north * dy) / length),
                                    float((north * dx - east * dy) / length)});
            } else if (line.rfind("vt ", 0) == 0) {
                const char* cursor = line.data() + 3;
                texcoords.push_back({number<float>(cursor, end), number<float>(cursor, end)});
            } else if (line.rfind("usemtl ", 0) == 0) {
                const auto name = line.substr(7, line.find_last_not_of("\r \t") - 6);
                const auto [entry, inserted] = materialIds.try_emplace(name, materials.size());
                if (inserted) {
                    materials.push_back(name);
                }
                material = entry->second;
            } else if (line.rfind("f ", 0) == 0) {
                const char* cursor = line.data() + 2;
                Face face{};
                face.material = material;
                for (std::size_t i = 0; i < 3; ++i) {
                    const auto point = number<std::uint32_t>(cursor, end);
                    if (cursor == end || *cursor++ != '/') {
                        throw std::runtime_error("Missing face UV in OBJ");
                    }
                    const auto texture = number<std::uint32_t>(cursor, end);
                    if (point == 0 || point > positions.size() || texture == 0 || texture > texcoords.size()) {
                        throw std::runtime_error("Invalid OBJ vertex or UV index");
                    }
                    face.indices[i] = point - 1;
                    face.uv[i] = texcoords[texture - 1];
                    while (cursor < end && *cursor != ' ' && *cursor != '\t' && *cursor != '\r') {
                        ++cursor;
                    }
                }
                if (cursor != end && std::string_view(cursor, end - cursor).find_first_not_of(" \t\r") != std::string_view::npos) {
                    throw std::runtime_error("Expected triangulated OBJ faces");
                }
                if (overlaps(face, corridor, float(length), float(margin))) {
                    faces.push_back(face);
                }
            }
        }
        const std::uint32_t counts[] = {std::uint32_t(positions.size()),
                                        std::uint32_t(faces.size()), std::uint32_t(materials.size())};
        write(counts, 3);
        write(positions.data(), positions.size());
        write(faces.data(), faces.size());
        for (const auto& name : materials) {
            std::cout << name << '\n';
        }
        if (!std::cout) {
            throw std::runtime_error("Failed to write cropped photomesh");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
