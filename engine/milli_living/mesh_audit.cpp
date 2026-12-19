// Everyday visual observer. No dynamics callbacks or contact filters.
// All transforms, vertices, separating planes and distances use millimetres.
// Build one BVH per part. A strict triangle crossing suffices for a robot
// self-intersection. For scene solids we instead require a depth witness.
#include <algorithm>
#include <cmath>
#include <new>
#include <stdexcept>
#include <vector>

namespace {
using namespace std;
struct V {
    double x, y, z;
    double &operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    V operator+(V a) const { return {x + a.x, y + a.y, z + a.z}; }
    V operator-(V a) const { return {x - a.x, y - a.y, z - a.z}; }
    V operator*(double s) const { return {x * s, y * s, z * s}; }
    double dot(V a) const { return x * a.x + y * a.y + z * a.z; }
    V ab() const { return {abs(x), abs(y), abs(z)}; }
};
struct R {
    V v[3];
    V operator*(V a) const { return {v[0].dot(a), v[1].dot(a), v[2].dot(a)}; }
    V ext(V a) const { return {v[0].ab().dot(a), v[1].ab().dot(a), v[2].ab().dot(a)}; }
    R tr() const {
        return {V{v[0].x, v[1].x, v[2].x}, V{v[0].y, v[1].y, v[2].y}, V{v[0].z, v[1].z, v[2].z}};
    }
    R operator*(const R &b) const {
        R t = b.tr();
        return R{t * v[0], t * v[1], t * v[2]};
    }
};
struct Box {
    V c, h;
    bool hit(Box b, double d = 0.) const {
        V r = (c - b.c).ab(), s = h + b.h;
        return r.x + d < s.x && r.y + d < s.y && r.z + d < s.z;
    }
    Box transform(V p, R A) const { return {p + A * c, A.ext(h)}; }
};
struct Tri {
    V a, b, c;
};
struct Node {
    Box box;
    int start, end, left, right;
};
// Extra separating planes for thin rotated panels. Use only to reject
// candidates. A slab can never furnish a positive overlap witness.
struct Slab {
    V n = {};
    double lo = 0., hi = 0.;
    bool separates(Box b, V p, R r, double depth) const {
        double c = (p + r * b.c).dot(n);
        double radius = (r.tr() * n).ab().dot(b.h);
        return c + radius < lo + depth || c - radius > hi - depth;
    }
};
struct Mesh {
    Slab slab[3];
    int kind = 0;
    V size = {};
    Box root = {};
    vector<Tri> tris;
    vector<Box> bounds;
    vector<Node> tree;
    int build(int lo, int hi) {
        int id = int(tree.size());
        tree.emplace_back();
        V a = tris[lo].a, b = a;
        for (int j = lo; j < hi; j++)
            for (auto v : {tris[j].a, tris[j].b, tris[j].c})
                for (int k = 0; k < 3; k++) {
                    a[k] = min(a[k], v[k]);
                    b[k] = max(b[k], v[k]);
                }
        Box box = {(a + b) * .5, (b - a) * .5};
        int L = -1, H = -1;
        if (hi - lo > 4) {
            int ax = box.h.y > box.h.x ? 1 : 0;
            if (box.h.z > box.h[ax])
                ax = 2;
            int mid = (lo + hi) / 2;
            nth_element(tris.begin() + lo, tris.begin() + mid, tris.begin() + hi,
                        [=](const Tri &u, const Tri &v) {
                            return (u.a + u.b + u.c)[ax] < (v.a + v.b + v.c)[ax];
                        });
            L = build(lo, mid);
            H = build(mid, hi);
        }
        tree[id] = {box, lo, hi, L, H};
        return id;
    }
};
static V cross(V a, V b) {
    return V{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static void fit(Mesh &m) {
    V maximum = {};
    for (auto &t : m.tris) {
        V n = cross(t.b - t.a, t.c - t.a);
        for (int k = 0; k < 3; k++) {
            if (abs(n[k]) > maximum[k]) {
                maximum[k] = abs(n[k]);
                m.slab[k].n = n;
            }
        }
    }
    for (auto &slab : m.slab) {
        V n = slab.n;
        if (n.dot(n) < 1.e-20) {
            slab.lo = -1.e30;
            slab.hi = 1.e30;
            continue;
        }
        slab.n = n = n * (1. / sqrt(n.dot(n)));
        slab.lo = slab.hi = m.tris[0].a.dot(n);
        for (auto &t : m.tris)
            for (V v : {t.a, t.b, t.c}) {
                double x = v.dot(n);
                slab.lo = min(slab.lo, x);
                slab.hi = max(slab.hi, x);
            }
    }
}
static bool edge(const Tri &t, V p, V q, V &z) {
    V a = t.b - t.a, b = t.c - t.a, r = q - p, d = p - t.a;
    V h = cross(r, b);
    double det = a.dot(h);
    // Endpoints must be strictly on opposite sides. The contact must
    // penetrate a face interior, not skim an edge or coincide with a coplanar face.
    V n = cross(a, b);
    double eps = 1.e-6 * sqrt(n.dot(n));
    double e0 = d.dot(n), e1 = (q - t.a).dot(n);
    if (!((e0 < -eps && e1 > eps) || (e1 < -eps && e0 > eps)) || abs(det) < 1.e-14)
        return false;
    double u = d.dot(h) / det;
    if (u <= 1.e-10 || u >= 1. - 1.e-10)
        return false;
    V e = cross(d, a);
    double v = r.dot(e) / det;
    if (v <= 1.e-10 || u + v >= 1. - 1.e-10)
        return false;
    double w = b.dot(e) / det;
    if (w < 1.e-7 || w > 1. - 1.e-7)
        return false;
    z = p + r * w;
    return true;
}
// Bound displacement between two relative rigid transforms over the entire
// source box. Reuse only a certified separation. The lower bound may shrink
// to zero (surfaces in contact), in which case we test the next pose too.
struct Certificate {
    V pos = {};
    R rot = {};
    double gap = 0.;
    bool valid(Box box, V p, R t) const {
        if (gap <= 0.)
            return false;
        V d = (p + t * box.c - pos - rot * box.c).ab();
        for (int k = 0; k < 3; k++)
            d[k] += (t.v[k] - rot.v[k]).ab().dot(box.h);
        return d.dot(d) < gap * gap;
    }
};
static double apart(Box a, Box b) {
    V z = (a.c - b.c).ab() - a.h - b.h;
    return max({z.x, z.y, z.z});
}
static Box bounds(const Tri &a) {
    V lo = {min({a.a.x, a.b.x, a.c.x}), min({a.a.y, a.b.y, a.c.y}), min({a.a.z, a.b.z, a.c.z})};
    V hi = {max({a.a.x, a.b.x, a.c.x}), max({a.a.y, a.b.y, a.c.y}), max({a.a.z, a.b.z, a.c.z})};
    return {(lo + hi) * .5, (hi - lo) * .5};
}
// A separating face plane or edge pair supplies a lower bound on distance.
static double sep(const Tri &a, const Tri &b, V n) {
    double x = n.dot(a.a), y = n.dot(a.b), z = n.dot(a.c);
    double u = n.dot(b.a), v = n.dot(b.b), w = n.dot(b.c);
    double d = max(min({x, y, z}) - max({u, v, w}), min({u, v, w}) - max({x, y, z}));
    return d > 0. ? d / sqrt(n.dot(n)) : 0.;
}
static bool at(const Mesh &a, const Mesh &b, int i, int j, V p, R T, V &z, double &gap) {
    auto &u = a.tree[i];
    auto &v = b.tree[j];
    if (apart(u.box.transform(p, T), v.box) > gap)
        return false;
    if (u.left < 0 && v.left < 0) {
        for (int k = u.start; k < u.end; k++) {
            auto &g = a.tris[k];
            Tri f = {p + T * g.a, p + T * g.b, p + T * g.c};
            auto box = bounds(f);
            if (apart(box, v.box) > gap)
                continue;
            for (int l = v.start; l < v.end; l++) {
                auto &h = b.tris[l];
                if (apart(box, b.bounds[l]) > gap)
                    continue;
                double d = sep(f, h, cross(h.b - h.a, h.c - h.a));
                if (d == 0.)
                    d = sep(f, h, cross(f.b - f.a, f.c - f.a));
                if (d > 0.) {
                    gap = min(gap, d);
                    continue;
                }
                if (edge(h, f.a, f.b, z) || edge(h, f.b, f.c, z) || edge(h, f.c, f.a, z) ||
                    edge(f, h.a, h.b, z) || edge(f, h.b, h.c, z) || edge(f, h.c, h.a, z))
                    return true;
                if (gap > 0.) {
                    for (V e : {f.a - f.b, f.b - f.c, f.c - f.a})
                        for (V r : {h.a - h.b, h.b - h.c, h.c - h.a})
                            d = max(d, sep(f, h, cross(e, r)));
                    gap = min(gap, d);
                }
            }
        }
        return false;
    }
    if (v.left < 0 || (u.left >= 0 && u.box.h.dot(u.box.h) > v.box.h.dot(v.box.h)))
        return at(a, b, u.left, j, p, T, z, gap) || at(a, b, u.right, j, p, T, z, gap);
    return at(a, b, i, v.left, p, T, z, gap) || at(a, b, i, v.right, p, T, z, gap);
}
// Squared distance to a triangular patch, including degenerate edges.
static double norm2(V p) { return p.dot(p); }
static double segment(V p, V a, V b) {
    V u = b - a;
    return norm2(p - a - u * clamp(u.dot(p - a) / max(norm2(u), 1.e-32), 0., 1.));
}
static double patch(V p, const Tri &t) {
    V a = t.a, b = t.b, c = t.c, n = cross(b - a, c - a);
    if (norm2(n) > 1.e-26 && cross(b - a, p - a).dot(n) >= 0 && cross(c - b, p - b).dot(n) >= 0 &&
        cross(a - c, p - c).dot(n) >= 0) {
        double h = n.dot(p - a);
        return h * h / norm2(n);
    }
    return min({segment(p, a, b), segment(p, b, c), segment(p, c, a)});
}
static double lower(V p, Box box) {
    V v = (p - box.c).ab() - box.h;
    return norm2({max(0., v.x), max(0., v.y), max(0., v.z)});
}
static void nearest(const Mesh &m, int id, V p, double &best, const Tri *&face) {
    const auto &u = m.tree[id];
    if (u.left < 0) {
        for (int i = u.start; i < u.end; i++) {
            const Tri &t = m.tris[i];
            double z = patch(p, t);
            if (z < best) {
                best = z;
                face = &t;
            }
        }
        return;
    }
    int a = u.left, b = u.right;
    double x = lower(p, m.tree[a].box), y = lower(p, m.tree[b].box);
    if (x > y) {
        swap(x, y);
        swap(a, b);
    }
    if (x < best)
        nearest(m, a, p, best, face);
    if (y < best)
        nearest(m, b, p, best, face);
}
// Parity on a closed boundary. A ray through a triangulation seam is
// ambiguous, so retry with a different direction rather than count twice.
static int ray(const Mesh &m, int id, V p, V r, V inv) {
    const Node &u = m.tree[id];
    V a = u.box.c - u.box.h - p, b = u.box.c + u.box.h - p;
    double t0 = 0, t1 = 1.e30;
    for (int k = 0; k < 3; k++) {
        double x = a[k] * inv[k], y = b[k] * inv[k];
        t0 = max(t0, min(x, y));
        t1 = min(t1, max(x, y));
    }
    if (t0 > t1)
        return 0;
    if (u.left >= 0) {
        int x = ray(m, u.left, p, r, inv), y = ray(m, u.right, p, r, inv);
        return x < 0 || y < 0 ? -1 : x + y;
    }
    int count = 0;
    for (int i = u.start; i < u.end; i++) {
        auto &t = m.tris[i];
        V d = p - t.a, e = t.b - t.a, f = t.c - t.a, h = cross(r, f);
        double det = e.dot(h);
        if (abs(det) < 1.e-14)
            continue;
        double x = d.dot(h) / det;
        if (x < -1.e-9 || x > 1. + 1.e-9)
            continue;
        V g = cross(d, e);
        double y = r.dot(g) / det;
        if (y < -1.e-9 || x + y > 1. + 1.e-9 || f.dot(g) / det <= 0)
            continue;
        if (x < 1.e-9 || y < 1.e-9 || x + y > 1. - 1.e-9)
            return -1;
        ++count;
    }
    return count;
}
static bool inside(const Mesh &m, V p) {
    for (V r : {V{1., .3123187, -.75213}, V{-.31679, 1., .532135}, V{.34671, -.528781, 1.},
                V{-.768315, -.15371, -1.}}) {
        int n = ray(m, 0, p, r, {1 / r.x, 1 / r.y, 1 / r.z});
        if (n >= 0)
            return n % 2 != 0;
    }
    throw runtime_error("ambiguous closed-mesh ray");
}
// Distance to the nearest boundary from an interior point of an ellipsoid.
// q is the contact in unit-sphere coordinates, so q / radii is a support
// normal. The Lagrange multiplier is bracketed by the shortest squared
// radius. On a symmetry plane its endpoint can be the minimizer.
static double ellipsoid(V p, V radii, V &q) {
    V w = {radii.x * radii.x, radii.y * radii.y, radii.z * radii.z};
    int k = w.y < w.x ? 1 : 0;
    if (w.z < w[k])
        k = 2;
    V scaled = {p.x * radii.x, p.y * radii.y, p.z * radii.z};
    auto contact = [&](double lambda) {
        V u = {};
        for (int i = 0; i < 3; i++)
            if (w[i] > lambda)
                u[i] = scaled[i] / (w[i] - lambda);
        return u;
    };
    double lo = 0., hi = w[k];
    for (int i = 0; i < 60; i++) {
        double mid = (lo + hi) * .5;
        if (mid == lo || mid == hi)
            break;
        if (norm2(contact(mid)) > 1.)
            hi = mid;
        else
            lo = mid;
    }
    q = contact(lo);
    q[k] = copysign(sqrt(max(0., 1. - norm2(q) + q[k] * q[k])), p[k]);
    return sqrt(norm2(V{q.x * radii.x, q.y * radii.y, q.z * radii.z} - p));
}
struct Result {
    double depth, frame;
    V point;
    double first;
};
struct Search {
    const Mesh &target;
    Result &best;
    double limit;
    int frame;
    double floor() const { return best.depth > limit ? best.depth + 0.01 : limit; }
    void keep(V p, double d) {
        if (d > limit && d > best.depth) {
            if (best.depth <= limit)
                best.first = frame;
            best.point = p;
            best.depth = d;
            best.frame = frame;
        }
    }
    // One source triangle in target coordinates. Unsigned distance to a
    // *single* target triangle is convex, so the largest vertex distance is
    // an upper bound over the entire patch. Never fill a hollow shell.
    void test(V a, V b, V c) {
        V low = {min({a.x, b.x, c.x}), min({a.y, b.y, c.y}), min({a.z, b.z, c.z})};
        V high = {max({a.x, b.x, c.x}), max({a.y, b.y, c.y}), max({a.z, b.z, c.z})};
        if (!target.root.hit({(low + high) * .5, (high - low) * .5}, floor()))
            return;
        V p = (a + b + c) * (1. / 3);
        if (target.kind == 7) {
            const Tri *face = nullptr;
            double d = 1.e100;
            nearest(target, 0, p, d, face);
            double radius = max({norm2(a - p), norm2(b - p), norm2(c - p)});
            double cutoff = floor();
            if (d < cutoff * cutoff &&
                max({patch(a, *face), patch(b, *face), patch(c, *face)}) <= cutoff * cutoff)
                return;
            double dist = sqrt(d);
            if (dist + sqrt(radius) <= cutoff)
                return;
            if (dist > cutoff || radius < d) {
                if (inside(target, p))
                    keep(p, dist);
                else if (sqrt(radius) - dist <= cutoff)
                    return;
            }
            // At the boundary this is a numerical tolerance, not a replacement
            // for the 1 mm scoring threshold. Only verified inside points score.
            if (radius < 1.e-12 || dist + sqrt(radius) <= floor())
                return;
        } else {
            V normal = {}, s = target.size, q = p;
            if (target.kind == 6) {
                auto depth = [s](V u) {
                    V z = s - u.ab();
                    return min({z.x, z.y, z.z});
                };
                keep(a, depth(a));
                keep(b, depth(b));
                keep(c, depth(c));
                keep(p, depth(p));
                if (!target.root.hit({(low + high) * .5, (high - low) * .5}, floor()))
                    return;
            } else {
                if (target.kind == 3)
                    q.z -= clamp(p.z, -s.y, s.y);
                if (target.kind == 5)
                    q.z = 0;
                if (target.kind == 4)
                    q = {q.x / s.x, q.y / s.y, q.z / s.z};
                double r = sqrt(norm2(q));
                normal = r > 1.e-20 ? q * (1 / r) : V{1, 0, 0};
                double depth = s.x - r;
                if (target.kind == 4) {
                    depth = r < 1. ? ellipsoid(p, s, normal) : 0.;
                    normal = {normal.x / s.x, normal.y / s.y, normal.z / s.z};
                }
                if (target.kind == 5)
                    depth = min(depth, s.y - abs(p.z));
                keep(p, depth);
                double support = target.kind == 4 ? 1. : s.x;
                if (target.kind == 3)
                    support += abs(normal.z) * s.y;
                if (min({normal.dot(a), normal.dot(b), normal.dot(c)}) >=
                    support - floor() * sqrt(norm2(normal)))
                    return;
            }
            V e = target.root.h;
            if (min({e.x, e.y, e.z}) <= floor() || norm2(high - low) < 1.e-12)
                return;
        }
        double x = norm2(a - b), y = norm2(b - c), z = norm2(c - a);
        if (y > x && y >= z)
            swap(a, c);
        else if (z > x && z >= y)
            swap(b, c);
        V mid = (a + b) * .5;
        test(a, mid, c);
        test(mid, b, c);
    }
    void visit(const Mesh &m, int id, V p, R r) {
        const Node &u = m.tree[id];
        if (!target.root.hit(u.box.transform(p, r), floor()))
            return;
        if (target.kind == 7)
            for (auto &slab : target.slab)
                if (slab.separates(u.box, p, r, floor()))
                    return;
        if (u.left >= 0) {
            visit(m, u.left, p, r);
            visit(m, u.right, p, r);
        } else
            for (int k = u.start; k < u.end; k++) {
                const auto &t = m.tris[k];
                test(p + r * t.a, p + r * t.b, p + r * t.c);
            }
    }
};
struct Pair {
    int i, j, cross_only, stationary;
};
struct Scene {
    vector<Mesh> shapes;
};
// Layout shared with mesh_audit.py. Never let a C++ exception cross ctypes.
static_assert(sizeof(Result) == 6 * sizeof(double) && sizeof(R) == 9 * sizeof(double));
static_assert(sizeof(int) == 4 && sizeof(Pair) == 4 * sizeof(int));
} // namespace

extern "C" {
Scene *mesh_create() noexcept { return new (nothrow) Scene; }
void mesh_free(Scene *c) noexcept { delete c; }
int mesh_add(Scene *c, int kind, const V *size, const V *v, const int *f, int n) noexcept {
    try {
        Mesh &m = c->shapes.emplace_back();
        m.kind = kind;
        if (n > 0) {
            m.tris.reserve(n);
            for (int k = 0; k < n; k++)
                m.tris.push_back({v[f[3 * k]], v[f[3 * k + 1]], v[f[3 * k + 2]]});
            m.tree.reserve(size_t(n));
            m.build(0, n);
            m.root = m.tree[0].box;
            fit(m);
            m.bounds.reserve(n);
            for (auto &t : m.tris)
                m.bounds.push_back(bounds(t));
        } else {
            m.size = *size;
            V s = *size;
            if (kind == 5)
                s = {s.x, s.x, s.y};
            if (kind == 3)
                s = {s.x, s.x, s.x + s.y};
            if (kind == 2)
                s = {s.x, s.x, s.x};
            m.root = {{}, s};
        }
        return 0;
    } catch (...) {
        return -1;
    }
}
int mesh_check(Scene *c, int frames, const V *pos, const R *rot, int npairs, const Pair *pairs,
               double limit, Result *out) noexcept {
    try {
        int n = int(c->shapes.size());
        vector<Box> boxes(n);
        vector<Certificate> cache(npairs);
        for (int h = 0; h < frames; h++, pos += n, rot += n) {
            for (int i = 0; i < n; i++)
                boxes[i] = c->shapes[i].root.transform(pos[i], rot[i]);
            for (int idx = 0; idx < npairs; idx++) {
                auto [i, j, check, stationary] = pairs[idx];
                if (stationary && h)
                    continue;
                if (!boxes[i].hit(boxes[j]))
                    continue;
                const Mesh &a = c->shapes[i], &b = c->shapes[j];
                Result &res = out[idx];
                R t = rot[j].tr();
                V p = t * (pos[i] - pos[j]);
                R r = t * rot[i];
                if (check) {
                    V z = {};
                    auto &cert = cache[idx];
                    if (res.depth != 0 || cert.valid(a.root, p, r))
                        continue;
                    double gap = .1;
                    if (at(a, b, 0, 0, p, r, z, gap))
                        res = {-1., double(h), z, double(h)};
                    else
                        cert = {p, r, gap - 1.e-8};
                } else {
                    Search s{b, res, limit, h};
                    auto e = b.root.h;
                    if (min({e.x, e.y, e.z}) > s.floor())
                        s.visit(a, 0, p, r);
                }
            }
        }
        return 0;
    } catch (...) {
        return -1;
    }
}
}
