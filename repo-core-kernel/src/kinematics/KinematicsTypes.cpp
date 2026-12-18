#include "robotcore/kinematics/KinematicsTypes.hpp"
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include <algorithm>
#include <cmath>
namespace robotcore::kinematics {
int ConfigFlags::encode() const noexcept {
        return (static_cast<int>(shoulder) << 2) |
               (static_cast<int>(elbow) << 1) |
               static_cast<int>(wrist);
    }

ConfigFlags ConfigFlags::decode(int v) noexcept {
        ConfigFlags f;
        f.shoulder = (v & 0x4) ? ShoulderConfig::RIGHT : ShoulderConfig::LEFT;
        f.elbow    = (v & 0x2) ? ElbowConfig::DOWN : ElbowConfig::UP;
        f.wrist    = (v & 0x1) ? WristConfig::FLIP : WristConfig::NO_FLIP;
        return f;
    }

bool Pose::IsValid() const noexcept {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
               std::isfinite(qw) && std::isfinite(qx) &&
               std::isfinite(qy) && std::isfinite(qz);
    }

bool Pose::IsOrientationValid(double tol) const noexcept {
        const double norm = std::sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
        return std::abs(norm - 1.0) < tol;
    }

bool IKSolutionSet::HasAnySolution() const noexcept {
        for (const auto& s : solutions) if (s.valid) return true;
        return false;
    }

size_t IKSolutionSet::ValidCount() const noexcept {
        size_t n = 0;
        for (const auto& s : solutions) if (s.valid) ++n;
        return n;
    }

std::optional<IKSolution> IKSolutionSet::ClosestTo(const JointVector& reference) const {
        std::optional<IKSolution> best;
        double best_dist = std::numeric_limits<double>::max();

        for (const auto& s : solutions) {
            if (!s.valid) continue;
            double dist = 0.0;
            const size_t n = std::min(s.joints.size(), reference.size());
            for (size_t i = 0; i < n; ++i) {
                const double diff = s.joints[i] - reference[i];
                dist += diff * diff;
            }
            if (dist < best_dist) {
                best_dist = dist;
                best = s;
            }
        }
        return best;
    }

bool RobotKinConfig::AnalyticalCompatible() const noexcept {
        if (ik_solver == IKSolverType::NUMERICAL || wrist_type != WristType::SPHERICAL ||
            dh_table.convention != DHConvention::STANDARD_DH) return false;
        // Unpopulated default skeleton checks high-level flags; solvers enforce full 6R Pieper DH.
        if (num_joints == 0 && joints.empty()) return true;
        return IsPieperSphericalWristCompatible(*this);
    }

double DegToRad(double deg) noexcept { return deg * DEG_TO_RAD; }

double RadToDeg(double rad) noexcept { return rad * RAD_TO_DEG; }

double NormalizeAngle(double angle) noexcept {
    if (!std::isfinite(angle)) return angle;
    const double r = std::remainder(angle, 2.0 * PI);
    return (r <= -PI) ? (r + 2.0 * PI) : r;
}

bool IsNearZero(double v, double tol) noexcept {
    return std::abs(v) < tol;
}
}
