#ifndef DB_TSDF_GLB_WRITER_HPP
#define DB_TSDF_GLB_WRITER_HPP

/*
 * glb_writer.hpp
 * --------------
 * Minimal, dependency-free glTF 2.0 binary (.glb) writer for a single
 * untextured triangle mesh: float32 POSITION + NORMAL, uint32 indices and one
 * plain double-sided grey material. Used as 3D Tiles content by tiles_builder.hpp.
 *
 * Axes: the caller supplies glTF axes (Y up). The 3D Tiles client converts
 * glTF Y-up to the tile's Z-up frame, so ENU (e, n, u) must be written as
 * (e, u, -n) (a proper rotation, winding is preserved).
 */

#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace db_tsdf {
namespace glb {

namespace detail {

inline bool hostIsLittleEndian()
{
    const uint16_t v = 1;
    uint8_t b;
    std::memcpy(&b, &v, 1);
    return b == 1;
}

inline void put32(std::string& s, uint32_t v)
{
    for (int i = 0; i < 4; ++i) s.push_back(static_cast<char>((v >> (8 * i)) & 0xFFu));
}

inline std::string num(double v)
{
    std::ostringstream o;
    o.imbue(std::locale::classic());   // never a decimal comma, whatever the process locale is
    o.precision(9);
    o << v;
    return o.str();
}

}  // namespace detail

// pos/nrm: 3 floats per vertex (glTF axes). idx: 3 uint32 per triangle.
inline void writeGlb(const std::string& path,
                     const std::vector<float>& pos,
                     const std::vector<float>& nrm,
                     const std::vector<uint32_t>& idx)
{
    if (!detail::hostIsLittleEndian()) throw std::runtime_error("GLB writer requires a little-endian host.");
    if (pos.empty() || pos.size() % 3 != 0 || nrm.size() != pos.size() || idx.empty() || idx.size() % 3 != 0)
        throw std::invalid_argument("GLB writer: inconsistent mesh arrays.");

    const size_t nVert = pos.size() / 3;
    for (uint32_t i : idx)
        if (i >= nVert) throw std::invalid_argument("GLB writer: index out of range.");

    float mn[3] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    float mx[3] = {-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};
    for (size_t v = 0; v < nVert; ++v)
        for (int k = 0; k < 3; ++k) {
            mn[k] = std::min(mn[k], pos[3 * v + k]);
            mx[k] = std::max(mx[k], pos[3 * v + k]);
        }

    const size_t posBytes = pos.size() * sizeof(float);
    const size_t nrmBytes = nrm.size() * sizeof(float);
    const size_t idxBytes = idx.size() * sizeof(uint32_t);
    const size_t binLen   = posBytes + nrmBytes + idxBytes;   // all multiples of 4 -> no inner padding

    std::string json;
    json += "{\"asset\":{\"version\":\"2.0\",\"generator\":\"db_tsdf\"},";
    json += "\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}],";
    json += "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1},\"indices\":2,\"material\":0}]}],";
    json += "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[0.7,0.7,0.7,1],"
            "\"metallicFactor\":0,\"roughnessFactor\":1},\"doubleSided\":true}],";
    json += "\"buffers\":[{\"byteLength\":" + std::to_string(binLen) + "}],";
    json += "\"bufferViews\":[";
    json += "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":" + std::to_string(posBytes) + ",\"target\":34962},";
    json += "{\"buffer\":0,\"byteOffset\":" + std::to_string(posBytes) + ",\"byteLength\":" + std::to_string(nrmBytes) + ",\"target\":34962},";
    json += "{\"buffer\":0,\"byteOffset\":" + std::to_string(posBytes + nrmBytes) + ",\"byteLength\":" + std::to_string(idxBytes) + ",\"target\":34963}],";
    json += "\"accessors\":[";
    json += "{\"bufferView\":0,\"componentType\":5126,\"count\":" + std::to_string(nVert) + ",\"type\":\"VEC3\",\"min\":[" +
            detail::num(mn[0]) + "," + detail::num(mn[1]) + "," + detail::num(mn[2]) + "],\"max\":[" +
            detail::num(mx[0]) + "," + detail::num(mx[1]) + "," + detail::num(mx[2]) + "]},";
    json += "{\"bufferView\":1,\"componentType\":5126,\"count\":" + std::to_string(nVert) + ",\"type\":\"VEC3\"},";
    json += "{\"bufferView\":2,\"componentType\":5125,\"count\":" + std::to_string(idx.size()) + ",\"type\":\"SCALAR\"}]}";
    while (json.size() % 4 != 0) json.push_back(' ');

    const uint32_t jsonLen = static_cast<uint32_t>(json.size());
    const uint32_t total   = 12u + 8u + jsonLen + 8u + static_cast<uint32_t>(binLen);

    std::string head;
    detail::put32(head, 0x46546C67u);   // "glTF"
    detail::put32(head, 2u);
    detail::put32(head, total);
    detail::put32(head, jsonLen);
    detail::put32(head, 0x4E4F534Au);   // "JSON"

    std::string binHead;
    detail::put32(binHead, static_cast<uint32_t>(binLen));
    detail::put32(binHead, 0x004E4942u);   // "BIN\0"

    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f.is_open()) throw std::runtime_error("Could not open " + path + " for writing.");
    f.write(head.data(), static_cast<std::streamsize>(head.size()));
    f.write(json.data(), static_cast<std::streamsize>(json.size()));
    f.write(binHead.data(), static_cast<std::streamsize>(binHead.size()));
    f.write(reinterpret_cast<const char*>(pos.data()), static_cast<std::streamsize>(posBytes));
    f.write(reinterpret_cast<const char*>(nrm.data()), static_cast<std::streamsize>(nrmBytes));
    f.write(reinterpret_cast<const char*>(idx.data()), static_cast<std::streamsize>(idxBytes));
    f.close();
    if (!f) throw std::runtime_error("Failed while writing " + path);
}

}  // namespace glb
}  // namespace db_tsdf

#endif  // DB_TSDF_GLB_WRITER_HPP
