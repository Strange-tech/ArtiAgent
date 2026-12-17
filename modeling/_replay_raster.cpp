// CPU-only orthographic replay. Input triangles stay in assembly coordinates.
#include <algorithm>
#include <cmath>
#include <cstdint>

struct Point {
    double x, y, z;
    Point operator-(Point b) const { return {x-b.x, y-b.y, z-b.z}; }
};

extern "C" void draw_part(int width, int height, uint8_t *pixels, float *depth,
                          int count, const float *mesh, const double *m, const uint8_t *color) {
    auto project = [m](const float *v) {
        return Point{m[0]*v[0]+m[1]*v[1]+m[2]*v[2]+m[3],
                     m[4]*v[0]+m[5]*v[1]+m[6]*v[2]+m[7],
                     m[8]*v[0]+m[9]*v[1]+m[10]*v[2]+m[11]};
    };
    for (int i = 0; i < count; ++i, mesh += 9) {
        const Point a = project(mesh), b = project(mesh+3), c = project(mesh+6);
        const Point u = b-a, v = c-a;
        // Screen Y points down. Cull back-facing and edge-on triangles.
        const double det = u.x*v.y-u.y*v.x;
        if (det >= -1e-10) continue;
        const int left = std::max(0, (int)std::ceil(std::min({a.x,b.x,c.x})));
        const int right = std::min(width-1, (int)std::floor(std::max({a.x,b.x,c.x})));
        const int top = std::max(0, (int)std::ceil(std::min({a.y,b.y,c.y})));
        const int bottom = std::min(height-1, (int)std::floor(std::max({a.y,b.y,c.y})));
        if (right < left || bottom < top) continue;

        const double nx = v.y*u.z-v.z*u.y, ny = v.z*u.x-v.x*u.z, nz = -det;
        const double inv = 1/std::sqrt(nx*nx+ny*ny+nz*nz);
        const double diffuse = std::max(0., (-.41*nx-.73*ny+.54*nz)*inv);
        const double sheen = std::pow(std::max(0., (-.2*nx-.4*ny+.89*nz)*inv), 20);
        const double brightness = .48 + .50*diffuse + (.12*nz-.13*ny)*inv;
        uint8_t rgb[3];
        for (int j=0; j<3; ++j)
            rgb[j] = (uint8_t)std::min(255., color[j]*brightness + 54*sheen + 9);

        for (int y = top; y <= bottom; ++y) {
            for (int x = left; x <= right; ++x) {
                const double r = ((x-a.x)*v.y-(y-a.y)*v.x)/det;
                const double s = ((y-a.y)*u.x-(x-a.x)*u.y)/det;
                if (r < -1e-8 || s < -1e-8 || r+s > 1+1e-8) continue;
                const double z = a.z + r*u.z + s*v.z;
                const int at = y*width+x;
                if (z <= depth[at]) continue;
                depth[at] = (float)z;
                std::copy(rgb, rgb+3, pixels+3*at);
            }
        }
    }
}
