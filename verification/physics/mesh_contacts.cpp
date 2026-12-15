// Sampled contacts on two rigid, outward-oriented triangle boundaries in mm.
// No convexification. A finite set of probes can miss edge/edge crossings.
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <vector>

namespace {
struct Vec {
    double x, y, z;
    double operator[](int k) const { return k == 0 ? x : k == 1 ? y : z; }
    Vec operator+(Vec b) const { return {x+b.x, y+b.y, z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x, y-b.y, z-b.z}; }
    Vec operator*(double s) const { return {x*s, y*s, z*s}; }
    double dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
    Vec cross(Vec b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
    double norm2() const { return dot(*this); }
    Vec unit() const { return *this * (1.0/std::sqrt(norm2())); }
};
Vec vec(const double *p) { return {p[0],p[1],p[2]}; }
struct Pose {
    Vec row[3], t;
    Pose(const double *r, const double *p): row{vec(r),vec(r+3),vec(r+6)}, t(vec(p)) {}
    Vec rotate(Vec p) const { return {row[0].dot(p),row[1].dot(p),row[2].dot(p)}; }
    Vec inverse_rotate(Vec p) const { return row[0]*p.x + row[1]*p.y + row[2]*p.z; }
};

constexpr double inf = std::numeric_limits<double>::infinity();
struct Box {
    Vec lo = {inf, inf, inf}, hi = {-inf, -inf, -inf};
    void add(Vec p) {
        lo = {std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
        hi = {std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
    }
    Box world(const Pose &pose) const {
        Box out;
        for (int i=0;i<8;++i) {
            Vec v{i&1 ? hi.x : lo.x,i&2 ? hi.y : lo.y,i&4 ? hi.z : lo.z};
            out.add(pose.rotate(v)+pose.t);
        }
        return out;
    }
    bool overlaps(const Box &b) const {
        // Include boundary touches and a floating-point cushion (millimetres).
        for (int k=0;k<3;++k)
            if (lo[k]>b.hi[k]+1.e-8 || b.lo[k]>hi[k]+1.e-8) return false;
        return true;
    }
    double dist2(Vec p) const {
        Vec a = lo-p, b = p-hi;
        return Vec{std::max(0.,std::max(a.x,b.x)),std::max(0.,std::max(a.y,b.y)),
                   std::max(0.,std::max(a.z,b.z))}.norm2();
    }
};

struct Hit {
    double dist2;
    Vec delta{}, normal{};
};

struct Triangle {
    Vec p[3], n, edge_n[3], vertex_n[3];
    Vec center() const { return (p[0]+p[1]+p[2])*(1./3); }
    // Project to the face or closest segment. Unit face normals prevent
    // cancellation in the barycentric determinant of very thin triangles.
    void query(Vec v, Hit &hit) const {
        const double h = n.dot(v-p[0]);
        if (h*h > hit.dist2) return;
        bool interior = true;
        for (int i=0; i<3; ++i) {
            const int j = (i+1)%3;
            Vec e = p[j]-p[i], q = v-p[i];
            if (e.cross(q).dot(n) > 0) continue;
            interior = false;
            double t = q.dot(e)/e.norm2();
            Vec diff = t<=0 ? q : t>=1 ? v-p[j] : q-e*t;
            if (diff.norm2() < hit.dist2)
                hit = {diff.norm2(), diff, t<=0 ? vertex_n[i] : t>=1 ? vertex_n[j] : edge_n[i]};
        }
        if (interior) hit = {h*h, n*h, n};
    }
};

struct Node {
    Box bounds;
    int start, end, left=-1, right=-1;
};

struct Contact {
    double gap;
    Vec pos, n;
};
struct Cached {
    Vec p{};
    double slack2 = 0;
};
struct History {
    double margin=-1, depth=-1;
    std::vector<Cached> points;
};

struct Surface {
    std::vector<Triangle> triangles;
    std::vector<Node> tree;
    std::vector<Vec> samples;
    Box envelope;
    std::map<uint64_t, History> cache;
    uint64_t id;
    Surface(const double *v, int nv, const int *faces, int nf, const double *s, int ns) {
        static std::atomic<uint64_t> next{0};
        id = ++next;
        std::vector<Vec> angle(nv);
        std::map<std::pair<int,int>,Vec> edge;
        triangles.reserve(nf);
        // Pseudonormals at vertices use incident corner angles. An edge
        // normal is the sum of adjacent face normals. Skip zero-area facets.
        std::vector<int> indices;
        auto key=[](int a, int b){return std::make_pair(std::min(a,b),std::max(a,b));};
        for (int i=0;i<nf;++i) {
            const int *f = faces + i*3;
            Triangle tri{};
            for (int k=0;k<3;++k) tri.p[k] = vec(v+3*f[k]);
            Vec n = (tri.p[1]-tri.p[0]).cross(tri.p[2]-tri.p[0]);
            if (n.norm2() == 0) continue;
            tri.n = n.unit();
            for (int k=0;k<3;++k) {
                Vec a=tri.p[(k+1)%3]-tri.p[k], b=tri.p[(k+2)%3]-tri.p[k];
                angle[f[k]]=angle[f[k]] + tri.n*std::atan2(std::sqrt(n.norm2()),a.dot(b));
                Vec &e=edge[key(f[k],f[(k+1)%3])];
                e=e+tri.n;
            }
            indices.push_back(i);
            triangles.push_back(tri);
        }
        for (size_t i=0;i<indices.size();++i) {
            const int *f = faces+indices[i]*3;
            for (int k=0;k<3;++k) {
                triangles[i].edge_n[k] = edge[key(f[k],f[(k+1)%3])];
                triangles[i].vertex_n[k] = angle[f[k]];
            }
        }
        for (int i=0;i<ns;++i) samples.push_back(vec(s+i*3));
        if (!triangles.empty()) {
            build(0,int(triangles.size()));
            envelope = tree[0].bounds;
            for (Vec p : samples) envelope.add(p);
        }
    }

    int build(int begin,int end) {
        int idx = int(tree.size());
        Node node{};
        node.start=begin;
        node.end=end;
        Box centers;
        for (int i=begin;i<end;++i) {
            for (auto v : triangles[i].p) node.bounds.add(v);
            centers.add(triangles[i].center());
        }
        tree.push_back(node);
        if (end-begin > 5) {
            Vec span=centers.hi-centers.lo;
            int axis=span.x>span.y?0:1;
            if (span.z>span[axis]) axis=2;
            const int mid = (begin+end)/2;
            std::nth_element(triangles.begin()+begin,triangles.begin()+mid,triangles.begin()+end,
                [axis](const Triangle &a,const Triangle &b){return a.center()[axis]<b.center()[axis];});
            int l=build(begin,mid), r=build(mid,end);
            tree[idx].left=l;
            tree[idx].right=r;
        }
        return idx;
    }

    void nearest(int idx, Vec p, Hit &hit) const {
        const auto &node = tree[idx];
        if (node.left == -1) {
            for (int i=node.start;i<node.end;++i) triangles[i].query(p,hit);
            return;
        }
        int l=node.left,r=node.right;
        double dl = tree[l].bounds.dist2(p), dr = tree[r].bounds.dist2(p);
        if (dr<dl) {std::swap(l,r); std::swap(dl,dr);}
        if (dl <= hit.dist2) nearest(l,p,hit);
        if (dr <= hit.dist2) nearest(r,p,hit);
    }

    // Count positive ray hits in a closed boundary, ignoring winding. A hit
    // on a shared edge or vertex invalidates this ray, not the whole query.
    int crossings(int idx, Vec p, Vec ray, Vec inv) const {
        const auto &node = tree[idx];
        double near=0, far=inf;
        for (int k=0; k<3; ++k) {
            double a=(node.bounds.lo[k]-p[k])*inv[k];
            double b=(node.bounds.hi[k]-p[k])*inv[k];
            near=std::max(near,std::min(a,b));
            far=std::min(far,std::max(a,b));
            if (near>far) return 0;
        }
        if (node.left!=-1) {
            int x=crossings(node.left,p,ray,inv);
            if (x<0) return -1;
            int y=crossings(node.right,p,ray,inv);
            return y<0 ? -1 : x+y;
        }
        int hits=0;
        for (int i=node.start; i<node.end; ++i) {
            const auto &tri=triangles[i];
            Vec a=tri.p[1]-tri.p[0], b=tri.p[2]-tri.p[0], q=p-tri.p[0];
            Vec h=ray.cross(b);
            double det=a.dot(h);
            if (std::abs(det)<1e-19) continue;
            double u=q.dot(h)/det;
            if (u < -1e-9 || u > 1+1e-9) continue;
            Vec z=q.cross(a);
            double v=ray.dot(z)/det;
            if (v < -1e-9 || u+v > 1+1e-9 || b.dot(z)/det <= 0) continue;
            if (std::min({u,v,1-u-v})<1e-9) return -1;
            ++hits;
        }
        return hits;
    }

    bool inside(Vec p, bool fallback) const {
        // A Boolean seam can make the nearest pseudonormal unreliable.
        // Require two net agreeing votes, retrying with non-axis-aligned
        // directions. Use the local sign only when no consensus is reached.
        int votes=0;
        for (Vec ray : {Vec{1.,.3121095,.4183171}, Vec{-.435311,1.,-.247887},
                        Vec{.598911,-.241331,1.}, Vec{-1.,.212717,-.679521},
                        Vec{.248723,-1.,.641721}}) {
            int count=crossings(0,p,ray,{1/ray.x,1/ray.y,1/ray.z});
            if (count<0) continue;
            votes+=(count%2) ? 1 : -1;
            if (std::abs(votes)==2) return votes>0;
        }
        return fallback;
    }

    void probe(const Surface &target, const Pose &a, const Pose &b, double direction,
               double margin,double depth,std::vector<Contact> &out) {
        auto &state = cache[target.id];
        if (state.depth!=depth || state.margin!=margin) {
            state.depth=depth;
            state.margin=margin;
            state.points.assign(samples.size(), Cached{});
        }
        const Vec offset = a.t-b.t;
        const double band = std::max(depth,margin);
        const double radius = band+0.45;
        for (size_t i=0;i<samples.size();++i) {
            Vec p = b.inverse_rotate(a.rotate(samples[i])+offset);
            if (target.tree[0].bounds.dist2(p)>margin*margin) continue;
            auto &last=state.points[i];
            // Signed distance is 1-Lipschitz in target coordinates. Cached
            // empty balls remain conservative across any rigid transform.
            if ((p-last.p).norm2()<last.slack2) continue;
            Hit hit{radius*radius};
            target.nearest(0,p,hit);
            last.p=p;
            if (hit.dist2>=radius*radius) {
                last.slack2=(radius-band)*(radius-band);
                continue;
            }
            double d=std::sqrt(hit.dist2);
            if (d>band) {
                // The side is unknown outside the band. Cache only a radius
                // safe for either sign, even when margin and depth differ.
                last.slack2=(d-band)*(d-band);
                continue;
            }
            const bool local_inside=hit.normal.dot(hit.delta)<0;
            if (d>1e-10 ? target.inside(p,local_inside) : local_inside) d=-d;
            const double slack=std::max(d-margin,-depth-d);
            if (slack>0) {
                last.slack2=slack*slack;
                continue;
            }
            last.slack2=0;
            if (std::abs(d)<=1e-10 && hit.normal.norm2()<1e-24) continue;
            Vec normal=std::abs(d)>1e-10 ? hit.delta*(1/d) : hit.normal.unit();
            out.push_back({d, b.rotate(p-hit.delta*.5)+b.t, b.rotate(normal)*direction});
        }
    }
};

// Start at the deepest probe. Cover different patches and normals while
// avoiding dozens of near-duplicate constraints at the same contact.
int reduce(std::vector<Contact> &rows, int limit, double *out) {
    if (rows.empty()) return 0;
    size_t next=std::min_element(rows.begin(),rows.end(),
        [](const Contact &a,const Contact &b){return a.gap<b.gap;})-rows.begin();
    std::vector<double> distance(rows.size(),inf);
    const double scale = std::max(1e-4,-rows[next].gap);
    int count = 0;
    while (count<limit) {
        const Contact &c=rows[next];
        *out++=c.gap;
        for (int i=0;i<3;++i) *out++=c.pos[i];
        for (int i=0;i<3;++i) *out++=c.n[i];
        ++count;
        double best=0;
        for (size_t i=0;i<rows.size();++i) {
            const auto &r=rows[i];
            double separation=(r.pos-c.pos).norm2() + (r.n-c.n).norm2()*4;
            double &d=distance[i];
            d=std::min(d,separation);
            if (d<0.15*0.15) continue;
            double score=d*(0.15+std::max(0.,-r.gap)/scale);
            if (score>best) {best=score; next=i;}
        }
        if (best==0) break;
    }
    return count;
}
} // namespace

extern "C" {
Surface *make_surface(const double *v,int nv,const int *f,int nf,const double *p,int np) {
    try {
        auto *s = new Surface(v,nv,f,nf,p,np);
        if (s->tree.empty()) {delete s; return nullptr;}
        return s;
    } catch (...) {return nullptr;}
}
void free_surface(Surface *s) {delete s;}
// Batch the zero-margin probes in body order, like itertools.combinations.
// A disjoint pair of transformed AABBs cannot yield a penetrating sample.
// Both probe directions and the full per-pair reduction remain unchanged.
int scene_contacts(Surface **s, int count, const double *r, const double *t,
                   int limit, int capacity, int *indices, double *out) {
    try {
        std::vector<Pose> poses;
        std::vector<Box> boxes;
        for (int i=0;i<count;++i) {
            poses.emplace_back(r+9*i,t+3*i);
            boxes.push_back(s[i]->envelope.world(poses.back()));
        }
        std::vector<Contact> rows;
        int total=0;
        for (int i=0;i<count;++i) for (int j=i+1;j<count;++j) {
            if (!boxes[i].overlaps(boxes[j])) continue;
            if (capacity-total<limit) return -2;
            rows.clear();
            s[i]->probe(*s[j],poses[i],poses[j],-1,0.,.6,rows);
            s[j]->probe(*s[i],poses[j],poses[i],+1,0.,.6,rows);
            int n=reduce(rows,limit,out+7*total);
            if (n) {
                *indices++=i; *indices++=j; *indices++=n;
                total+=n;
            }
        }
        return total;
    } catch (...) {return -1;}
}
int pair_contacts(Surface *a, const double *ra, const double *ta,
                  Surface *b, const double *rb, const double *tb,
                  double margin,double depth,int limit,double *out) {
    try {
        std::vector<Contact> rows;
        Pose pa(ra,ta), pb(rb,tb);
        a->probe(*b,pa,pb,-1,margin,depth,rows);
        b->probe(*a,pb,pa,+1,margin,depth,rows);
        return reduce(rows,limit,out);
    } catch (...) {return -1;}
}
}
