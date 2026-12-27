#include "contacts.hpp"
#include <algorithm>
#include <cmath>

namespace sim {

struct ContactSolver::Shape {
    Body* body;
    Box box;
    Vec3 axis[3] = {{1,0,0}, {0,1,0}, {0,0,1}};

    Shape(const Box& b, Body* owner = nullptr) : body(owner), box(b) {
        for (Vec3& v : axis) v = b.orientation.rotate(v);
    }
    Shape(Body& b) : Shape({b.position, b.half, b.friction, b.restitution, b.orientation}, &b) {}

    double radius(Vec3 n) const {
        return box.half.x * std::abs(dot(axis[0], n))
             + box.half.y * std::abs(dot(axis[1], n))
             + box.half.z * std::abs(dot(axis[2], n));
    }

    // Midpoint of the edge parallel to axis[i] and farthest along n.
    Vec3 edge(int i, Vec3 n) const {
        Vec3 p = box.center;
        for (int j = 0; j < 3; ++j)
            if (j != i) p += axis[j] * std::copysign(box.half[j], dot(axis[j], n));
        return p;
    }
};

// Clip a convex polygon to dot(p,n) <= offset. Each plane adds at most one vertex.
static int clip(Vec3* polygon, int count, Vec3 n, double offset) {
    Vec3 out[8];
    int size = 0;
    if (!count) return 0;
    Vec3 prev = polygon[count - 1];
    double d0 = dot(prev, n) - offset;
    for (int i = 0; i < count; ++i) {
        Vec3 p = polygon[i];
        double d1 = dot(p, n) - offset;
        if (d0 * d1 < 0) out[size++] = prev + (p - prev) * (d0 / (d0 - d1));
        if (d1 <= 0) out[size++] = p;
        prev = p;
        d0 = d1;
    }
    std::copy_n(out, size, polygon);
    return size;
}

void ContactSolver::collide(const Shape& a, const Shape& b, double dt) {
    // Test face normals and edge cross products. Keep the least penetration,
    // favouring a face manifold on ties. Normal points from B towards A.
    Vec3 delta = a.box.center - b.box.center, normal;
    double depth = INFINITY;
    int ai = -1, bi = -1;
    auto overlaps = [&](Vec3 n, int i, int j) {
        double distance = dot(n, delta);
        double overlap = a.radius(n) + b.radius(n) - std::abs(distance);
        if (overlap < 0) return false;
        if (overlap + 1e-7 < depth) {
            depth = overlap;
            normal = distance < 0 ? -n : n;
            ai = i;
            bi = j;
        }
        return true;
    };
    for (int i = 0; i < 3; ++i) if (!overlaps(b.axis[i], -1, i)) return;
    for (int i = 0; i < 3; ++i) if (!overlaps(a.axis[i], i, -1)) return;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            Vec3 axis = cross(a.axis[i], b.axis[j]);
            double len = length(axis);
            if (len > 1e-7 && !overlaps(axis / len, i, j)) return;
        }
    }

    double friction = std::sqrt(a.box.friction * b.box.friction);
    double restitution = std::max(a.box.restitution, b.box.restitution);
    auto add = [&](Vec3 point, double penetration) {
        Contact c{a.body, b.body, point, normal, friction};
        c.normalMass = 1 / c.inverseMass(normal);
        double speed = dot(c.velocity(), normal);
        // Correct overlap beyond 1 mm gradually. Suppress resting micro-bounces.
        c.target = std::clamp(0.2 * (penetration - 0.001) / dt, 0.0, 2.0);
        if (speed < -0.5) c.target = std::max(c.target, -restitution * speed);
        contacts.push_back(c);
    };

    if (ai >= 0 && bi >= 0) {
        // Edge contact at the midpoint of the shortest segment between the edges.
        Vec3 p = a.edge(ai, -normal), q = b.edge(bi, normal);
        Vec3 u = a.axis[ai], v = b.axis[bi];
        double uv = dot(u, v);
        double s = (dot(q - p, u) - uv * dot(q - p, v)) / (1 - uv * uv);
        double t = s * uv - dot(q - p, v);
        add((p + u * s + q + v * t) * 0.5, depth);
        return;
    }

    // Clip the opposing face against the four side planes of the reference face.
    const Shape& ref = ai >= 0 ? a : b;
    const Shape& inc = ai >= 0 ? b : a;
    int face = ai >= 0 ? ai : bi;
    Vec3 n = ai >= 0 ? -normal : normal;
    int k = 0;
    for (int i = 1; i < 3; ++i)
        if (std::abs(dot(inc.axis[i], n)) > std::abs(dot(inc.axis[k], n))) k = i;
    Vec3 center = inc.box.center - inc.axis[k] * std::copysign(inc.box.half[k], dot(n, inc.axis[k]));
    int x = (k + 1) % 3, y = (k + 2) % 3;
    Vec3 u = inc.axis[x] * inc.box.half[x], v = inc.axis[y] * inc.box.half[y];
    Vec3 polygon[8] = {center+u+v, center-u+v, center-u-v, center+u-v};
    int count = 4;
    for (int i = 0; i < 3; ++i) {
        if (i == face) continue;
        double c = dot(ref.box.center, ref.axis[i]);
        count = clip(polygon, count,  ref.axis[i], ref.box.half[i] + c);
        count = clip(polygon, count, -ref.axis[i], ref.box.half[i] - c);
    }
    for (int i = 0; i < count; ++i) {
        double d = ref.box.half[face] - dot(polygon[i] - ref.box.center, n);
        if (d >= -1e-8) add(polygon[i] + n * (0.5 * d), d);
    }
}

Vec3 ContactSolver::Contact::velocity() const {
    return a->pointVelocity(point) - (b ? b->pointVelocity(point) : Vec3{});
}

double ContactSolver::Contact::inverseMass(Vec3 direction) const {
    auto contribution = [&](Body& body) {
        Vec3 r = cross(point - body.position, direction);
        return body.invMass + dot(r, body.invInertia(r));
    };
    return contribution(*a) + (b ? contribution(*b) : 0);
}

void ContactSolver::Contact::apply(Vec3 impulse) {
    a->applyImpulse(impulse, point);
    if (b) b->applyImpulse(-impulse, point);
}

void ContactSolver::Contact::resolve() {
    double change = normalMass * (target - dot(velocity(), normal));
    double next = std::max(0.0, normalImpulse + change);
    apply(normal * (next - normalImpulse));
    normalImpulse = next;

    // Constrain the accumulated friction impulse to the Coulomb disk.
    Vec3 v = velocity();
    Vec3 slip = v - normal * dot(v, normal);
    double speed = length(slip);
    Vec3 impulse = tangentImpulse;
    if (speed > 1e-10) impulse -= slip / inverseMass(slip / speed);
    double limit = friction * normalImpulse;
    if (dot(impulse, impulse) > limit * limit) impulse = normalized(impulse) * limit;
    apply(impulse - tangentImpulse);
    tangentImpulse = impulse;
}

void ContactSolver::solve(Body* bodies, int count, const Box* obstacles, int obstacleCount, double dt) {
    contacts.clear();
    for (int i = 0; i < count; ++i) {
        Shape a(bodies[i]);
        // Reject distant obstacles using both shapes' world-aligned bounds.
        Vec3 extent{a.radius({1,0,0}), a.radius({0,1,0}), a.radius({0,0,1})};
        for (int j = 0; j < obstacleCount; ++j) {
            const Box& b = obstacles[j];
            Vec3 d = a.box.center - b.center, reach = extent + b.bounds();
            if (std::abs(d.x) <= reach.x && std::abs(d.y) <= reach.y && std::abs(d.z) <= reach.z)
                collide(a, b, dt);
        }
        for (int j = i + 1; j < count; ++j) collide(a, bodies[j], dt);
    }
    for (int pass = 0; pass < 8; ++pass)
        for (Contact& c : contacts) c.resolve();
}

} // namespace sim
