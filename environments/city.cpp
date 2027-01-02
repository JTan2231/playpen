#include "city.hpp"
#include <algorithm>
#include <fstream>
#include <stdexcept>

namespace environments {
namespace {

// Little-endian scene data produced by tools/la/pack.py.
struct Reader {
    std::ifstream file;

    explicit Reader(const char* path) : file(path, std::ios::binary) {
        if (!file) throw std::runtime_error(std::string("Cannot open ") + path);
        file.exceptions(std::ios::badbit | std::ios::failbit);
    }

    template<class T> T next() {
        T value;
        file.read(reinterpret_cast<char*>(&value), sizeof(T));
        return value;
    }

    template<class T> void array(std::vector<T>& v, std::size_t count) {
        v.resize(count);
        file.read(reinterpret_cast<char*>(v.data()), count * sizeof(T));
    }

    int word() { return next<std::uint16_t>(); }
    double coordinate() { return next<std::int32_t>() * .01; }
};

// Fit the observatory domes and station clock tower separately. A few
// horizontal roof contours miss these distinct profiles in the lidar.
void addLandmarks(std::vector<City::Face>& faces) {
    using sim::Vec3;
    auto quad = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 d, unsigned color) {
        faces.push_back({a,b,c,color});
        faces.push_back({c,d,a,color});
    };
    auto dome = [&](Vec3 center, double r) {
        auto vertex = [&](int i, int j) {
            double theta = i*sim::pi/16, phi = j*sim::pi/16;
            return center+r*Vec3{std::cos(theta)*std::cos(phi),std::sin(theta)*std::cos(phi),
                                 std::sin(phi)};
        };
        for (int i = 0; i < 32; ++i) {
            Vec3 a = vertex(i,0), b = vertex(i+1,0);
            quad({a.x,a.y,354.2},{b.x,b.y,354.2},b,a,0xf4e9cf);
            for (int j = 0; j < 8; ++j)
                quad(vertex(i,j),vertex(i+1,j),vertex(i+1,j+1),vertex(i,j+1),0x536d6b);
        }
    };
    dome({3076.98,9015.07,356.99},12.954);
    dome({3048.07,9044.34,358.89},4.572);
    dome({3106.73,9043.61,358.88},4.572);

    const Vec3 top{8868.83,2058.35,121.9}, up{0,0,1};
    Vec3 axis{.982,-.190,0};
    for (int i = 0; i < 4; ++i) {
        const Vec3 next = cross(up,axis);
        const Vec3 a = axis-next, b = axis+next;
        quad(top+4.75*a-25*up,top+4.75*b-25*up,top+4.75*b-5*up,top+4.75*a-5*up,0xffecd0);
        quad(top+4.75*a-5*up,top+4.75*b-5*up,top+3.7*b-5*up,top+3.7*a-5*up,0xffecd0);
        quad(top+3.7*a-5*up,top+3.7*b-5*up,top+3.7*b,top+3.7*a,0xffecd0);
        faces.push_back({top+4.3*a,top+4.3*b,top+1.8*up,0xb76f48});
        const Vec3 clock = top+4.77*axis-10.9*up;
        auto rim = [&](int j) {
            return clock+1.83*(std::cos(j*sim::pi/10)*next+std::sin(j*sim::pi/10)*up);
        };
        for (int j = 0; j < 20; ++j) faces.push_back({clock,rim(j),rim(j+1),0x424745});
        axis=next;
    }
}

} // namespace

City::City(const char* path) {
    Reader in(path);
    if (in.next<std::uint32_t>() != 0x31414c50) throw std::runtime_error("Unknown LA scene format");
    in.array(dem, cols * rows);
    for (int i = 0; i < rows; ++i)
        for (int j = i*cols + 1; j < (i+1)*cols; ++j) dem[j] += dem[j-1];
    in.array(cover, width * height / 4);
    static_assert(sizeof(Tree) == 6);
    in.array(trees, in.next<std::uint32_t>());
    ways.resize(in.next<std::uint32_t>());
    for (Way& way : ways) {
        way.surface = Surface(in.next<std::uint8_t>());
        way.bridge = in.next<std::uint8_t>();
        way.width = in.word() * .01;
        way.points.resize(in.word());
        for (auto& p : way.points) {
            p.x = in.coordinate();
            p.y = in.coordinate();
            p.z = way.bridge ? in.word() * .1 : elevation(p.x,p.y);
        }
    }
    labels.resize(in.next<std::uint32_t>());
    for (auto& label : labels) {
        double x = in.coordinate(), y = in.coordinate();
        label.point = {x, y, elevation(x,y)};
        label.rank = in.next<std::uint8_t>();
        label.text.resize(in.next<std::uint8_t>());
        in.file.read(label.text.data(), label.text.size());
    }
    buildings.resize(in.next<std::uint32_t>());
    for (Building& b : buildings) {
        b.tone = in.next<std::uint8_t>();
        b.roof = in.word() * .1;
        b.height = in.word() * .1;
        int rings = in.word(), n = in.word(), faces = in.word();
        in.array(b.ends, rings);
        b.corners.resize(n);
        for (auto& p : b.corners) {
            p.x = in.coordinate();
            p.y = in.coordinate();
            p.z = std::min(elevation(p.x,p.y), b.roof - b.height) - 1;
            b.center += p;
        }
        if (!n) throw std::runtime_error("Empty building");
        b.center = b.center / n;
        b.center.z = b.roof;
        b.radius = 0;
        for (auto p : b.corners) b.radius = std::max(b.radius, length(p-b.center));
        in.array(b.triangles, 3 * faces);
        if (b.ends.empty() || b.ends.back() != n || !std::is_sorted(b.ends.begin(), b.ends.end())
            || std::any_of(b.triangles.begin(), b.triangles.end(), [n](int i){ return i >= n; }))
            throw std::runtime_error("Invalid building mesh");
    }
    addLandmarks(landmarks);
}

double City::elevation(double x, double y) const {
    x = std::clamp(x, 0., double(width)) / 4;
    y = std::clamp(y, 0., double(height)) / 4;
    const int i = std::min(int(x), cols-2), j = std::min(int(y), rows-2);
    const double u = x-i, v = y-j;
    const auto* p = dem.data() + j*cols + i;
    return .1 * ((p[0]*(1-u) + p[1]*u)*(1-v) + (p[cols]*(1-u) + p[cols+1]*u)*v);
}

} // namespace environments
