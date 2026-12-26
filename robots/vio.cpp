#include "vio.hpp"
#include <algorithm>
#include <cmath>

namespace robots {
namespace {

using namespace sim;
constexpr double focal = RgbFrame::width*0.5;
constexpr double square(double x) { return x*x; }

Vec3 axis(int i) {
    Vec3 a;
    a[i] = 1;
    return a;
}

Quat rotation(Vec3 vector) {
    return Quat::axisAngle(normalized(vector),length(vector));
}

// Apply a change to three error coordinates, P <- F P F'. Only the
// affected rows and columns need to be touched, even with eight poses.
template<class Matrix, class Change>
void propagate(Matrix& covariance, int n, int index, Change change, double variance = 0) {
    for (int j = 0; j < n; ++j) {
        const Vec3 d = change([&](int k) {
            return Vec3{covariance[k][j],covariance[k+1][j],covariance[k+2][j]};
        });
        for (int i = 0; i < 3; ++i) covariance[index+i][j] += d[i];
    }
    for (int j = 0; j < n; ++j) {
        auto& r = covariance[j];
        const Vec3 d = change([&](int k) { return Vec3{r[k],r[k+1],r[k+2]}; });
        for (int i = 0; i < 3; ++i) r[index+i] += d[i];
    }
    for (int i = index; i < index+3; ++i) covariance[i][i] += variance;
}

} // namespace

VisualOdometry::VisualOdometry(CameraMount lens, Vec3 start) : lens(lens), state{start} {}

void VisualOdometry::predict(const Sample<ImuReading>& motion) {
    if (motion.tick <= state.tick) return;
    const double dt = double(motion.tick-state.tick)/tickRate;
    // Calibrate white noise on the stationary, level launch pad. Keep the
    // defaults if the stream starts late or the vehicle is already moving.
    if (stationary >= 0) {
        const Vec3 rest = motion.value.specificForce+Estimate::gravity;
        const Vec3 rate = motion.value.angularRate;
        if (motion.tick <= ticksAt(300) && length(rest) < 0.2 && length(rate) < 0.01) {
            ++stationary;
            forceVariance += (dot(rest,rest)/3-forceVariance)/stationary;
            rateVariance += (dot(rate,rate)/3-rateVariance)/stationary;
            state.tick = motion.tick; // Zero velocity while on the pad.
            return;
        }
        stationary = -1;
        // Small bias prior relative to per-sample noise. Avoid injecting
        // visible jitter into otherwise clean inertial measurements.
        for (int i = 0; i < 3; ++i) {
            covariance[accel+i][accel+i] = forceVariance*square(0.015);
            covariance[gyro+i][gyro+i] = rateVariance*square(0.015);
        }
    }
    const auto rate = motion.value.angularRate-gyroBias;
    const auto force = motion.value.specificForce-accelBias;
    state.update({motion.tick,{force,rate}});
    const auto q = state.orientation;
    const Vec3 a = q.rotate(force);

    // Propagate P as F P F' in the same order as Estimate::update.
    // A world-axis attitude error rotates the entire specific force,
    // including the large upward component that balances gravity.
    propagate(covariance,dimension(),angle,[&](auto get) {
        return -dt*q.rotate(get(gyro));
    },rateVariance*dt*dt);
    propagate(covariance,dimension(),v,[&](auto get) {
        return dt*(cross(get(angle),a)-q.rotate(get(accel)));
    },forceVariance*dt*dt);
    propagate(covariance,dimension(),p,[&](auto get) { return dt*get(v); });
    for (int i = 0; i < 3; ++i) {
        covariance[accel+i][accel+i] += dt*forceVariance*square(0.001);
        covariance[gyro+i][gyro+i] += dt*rateVariance*square(0.001);
    }
}

void VisualOdometry::clonePose() {
    // A completed track is consumed before its oldest pose leaves the
    // window. Marginalizing that pose just removes its rows and columns.
    if (count == window) {
        std::move(poses.begin()+1,poses.end(),poses.begin());
        --count;
        for (int i = 0; i < dimension(); ++i)
            for (int j = 0; j < dimension(); ++j)
                covariance[i][j] = covariance[i < base ? i : i+6][j < base ? j : j+6];
    }
    const int n = dimension();
    poses[count++] = {state.position,state.orientation,state.tick};
    for (int i = 0; i < 6; ++i) covariance[n+i] = covariance[i < 3 ? p+i : angle+i-3];
    for (int i = 0; i < dimension(); ++i)
        for (int j = 0; j < 6; ++j)
            covariance[i][n+j] = covariance[i][j < 3 ? p+j : angle+j-3];
}

void VisualOdometry::correct(const Row& h, double residual, double variance, Row& delta) {
    // Sequential scalar Kalman updates, linearized at one common estimate.
    Row ph{};
    for (int j = base; j < dimension(); ++j) {
        if (!h[j]) continue;
        residual -= h[j]*delta[j];
        for (int i = 0; i < dimension(); ++i) ph[i] += covariance[j][i]*h[j];
    }
    for (int i = base; i < dimension(); ++i) variance += h[i]*ph[i];
    for (int i = 0; i < dimension(); ++i) {
        const double gain = ph[i]/variance;
        delta[i] += gain*residual;
        for (int j = 0; j < dimension(); ++j) covariance[i][j] -= gain*ph[j];
    }
}

void VisualOdometry::constrain(const Track& track, int first, Row& delta) {
    // Intersect the sight lines by least squares, relative to the first
    // camera. A pair of planes through each ray contributes two equations.
    const int n = track.count;
    if (n < 3) return;
    std::array<Pose,window> cameras;
    Vec3 rows[3], rhs;
    for (int i = 0; i < n; ++i) {
        const Pose& body = poses[first+i];
        auto& camera = cameras[i];
        camera = {body.position+body.orientation.rotate(lens.offset),body.orientation*lens.rotation};
        for (int k : {1,2}) {
            const Vec3 normal = camera.orientation.rotate(axis(k)-track.rays[i][k]*axis(0));
            for (int j = 0; j < 3; ++j) rows[j] += normal[j]*normal;
            rhs += dot(normal,camera.position-cameras[0].position)*normal;
        }
    }
    const Vec3 bc = cross(rows[1],rows[2]);
    const double det = dot(rows[0],bc);
    // Reject nearly parallel rays after accounting for camera rotation.
    if (det < n*n*n*square(2/focal)) return;
    const Vec3 point = cameras[0].position +
        (rhs.x*bc+rhs.y*cross(rows[2],rows[0])+rhs.z*cross(rows[0],rows[1]))/det;

    struct Equation {
        Vec3 feature;
        Row h;
        double residual;
    };
    std::array<Equation,2*window> equations{};
    double error = 0;
    for (int i = 0; i < n; ++i) {
        const auto& camera = cameras[i];
        const Vec3 ray = camera.orientation.inverseRotate(point-camera.position);
        if (!(ray.x > 0.1 && ray.x < 30)) return;
        for (int k : {1,2}) {
            auto& eq = equations[2*i+k-1];
            // Pixel coordinates decrease along camera Y and Z. Derivatives
            // for the rotational part include the camera's arm from the IMU.
            const double ratio = ray[k]/ray.x;
            eq.residual = focal*(ratio-track.rays[i][k]);
            error += square(eq.residual);
            eq.feature = (focal/ray.x)*camera.orientation.rotate(ratio*axis(0)-axis(k));
            const Vec3 turn = cross(eq.feature,point-poses[first+i].position);
            const int offset = base+6*(first+i);
            for (int j = 0; j < 3; ++j) {
                eq.h[offset+j] = -eq.feature[j];
                eq.h[offset+3+j] = turn[j];
            }
        }
    }
    if (error > n*square(1.25)) return;

    // MSCKF nullspace projection. Orthogonal row rotations isolate the
    // three unknown feature coordinates in the first three equations.
    // The remaining equations constrain only motion and keep white noise.
    for (int k = 0; k < 3; ++k) {
        auto& a = equations[k];
        for (int i = k+1; i < 2*n; ++i) {
            auto& b = equations[i];
            if (b.feature[k] == 0) continue;
            const double norm = std::hypot(a.feature[k],b.feature[k]);
            const double c = a.feature[k]/norm, s = b.feature[k]/norm;
            auto rotate = [&](auto& x, auto& y) {
                const auto temp = c*x+s*y;
                y = c*y-s*x;
                x = temp;
            };
            rotate(a.feature,b.feature);
            rotate(a.residual,b.residual);
            for (int j = base+6*first; j < base+6*(first+n); ++j) rotate(a.h[j],b.h[j]);
        }
    }
    for (int i = 3; i < 2*n; ++i)
        correct(equations[i].h,equations[i].residual,square(0.8),delta);
    ++tracking.accepted;
    tracking.pixelRms += error/n;
}

void VisualOdometry::inject(const Row& delta) {
    auto part = [&](int i) { return Vec3{delta[i],delta[i+1],delta[i+2]}; };
    auto attitude = [&](Quat& q, int i) {
        const Vec3 d = part(i);
        const auto turn = rotation(d);
        q = turn*q;
        // Reset the left-multiplicative attitude error after injection.
        propagate(covariance,dimension(),i,[&](auto get) { return 0.5*cross(d,get(i)); });
        return turn;
    };
    state.position += part(p);
    state.velocity += part(v);
    attitude(state.orientation,angle);
    accelBias += part(accel);
    gyroBias += part(gyro);
    for (int i = 0, j = base; i < count; ++i, j += 6) {
        auto& pose = poses[i];
        const auto before = pose.position;
        pose.position += part(j);
        const auto turn = attitude(pose.orientation,j+3);
        corrections[i] = {pose.position-turn.rotate(before),turn,pose.tick};
    }
}

void VisualOdometry::refine(int tick, Vec3& origin, Quat& orientation) const {
    if (!tracking.accepted) return;
    // Older reconstruction frames move rigidly with the oldest retained
    // pose. Only relative motion inside the filter window is observable.
    int i = 0;
    while (i+1 < count && corrections[i].tick < tick) ++i;
    const auto& delta = corrections[i];
    origin = delta.position+delta.orientation.rotate(origin);
    orientation = delta.orientation*orientation;
}

bool VisualOdometry::observe(const Sample<RgbFrame>& image) {
    if (image.tick != state.tick || image.tick <= state.frameTick) return false;
    state.frameTick = image.tick;
    const Quat view = state.orientation*lens.rotation;
    const Quat previous = count ? poses[count-1].orientation*lens.rotation : view;
    const auto& features = tracker.track(image.value,Quat{view.w,-view.v}*previous);
    clonePose();
    tracking = {};
    for (const auto& feature : features) {
        auto [it, fresh] = tracks.try_emplace(feature.id);
        if (!fresh) ++tracking.tracked;
        auto& track = it->second;
        track.tick = image.tick;
        const auto ray = Camera::ray(feature.x,feature.y);
        track.rays[track.count++] = {1,ray.y/focal,ray.z/focal};
    }
    Row delta{};
    for (auto it = tracks.begin(); it != tracks.end();) {
        auto& track = it->second;
        const bool lost = track.tick != image.tick;
        if (lost || track.count == window) {
            constrain(track,count-track.count-int(lost),delta);
            track.count = 0; // A pixel measurement may enter the filter only once.
        }
        if (lost) it = tracks.erase(it);
        else ++it;
    }
    if (tracking.accepted) {
        inject(delta);
        tracking.pixelRms = std::sqrt(tracking.pixelRms/tracking.accepted);
    }
    auto sigma = [&](int i) {
        return std::sqrt(covariance[i][i]+covariance[i+1][i+1]+covariance[i+2][i+2]);
    };
    tracking.positionSigma = sigma(p);
    tracking.angleSigma = sigma(angle);
    return true;
}

} // namespace robots
