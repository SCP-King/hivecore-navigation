#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>

namespace n01_fast_lio_loc {

struct Pose4D {
  double x{0}, y{0}, z{0}, yaw{0};
  Eigen::Isometry3d isometry() const {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    t.translation() = Eigen::Vector3d(x, y, z);
    return t;
  }
  static Pose4D fromIsometry(const Eigen::Isometry3d &t) {
    return {t.translation().x(), t.translation().y(), t.translation().z(),
            std::atan2(t.linear()(1, 0), t.linear()(0, 0))};
  }
};

struct GroundPlane {
  bool valid{false}; double a{0}, b{0}, c{0};
  double z(double x, double y) const { return a*x + b*y + c; }
  static GroundPlane load(const std::string &path) {
    std::ifstream f(path); if (!f) return {};
    std::ostringstream ss; ss << f.rdbuf(); const std::string s = ss.str();
    const auto gp = s.find("\"ground\""); if (gp == std::string::npos) return {};
    const auto end = s.find('}', gp); const std::string g = s.substr(gp, end-gp);
    GroundPlane out;
    auto get = [&](const char *key, double &v) {
      std::regex r(std::string("\\\"") + key + "\\\"\\s*:\\s*([-+0-9.eE]+)");
      std::smatch m; if (!std::regex_search(g, m, r)) return false;
      try { v = std::stod(m[1].str()); return std::isfinite(v); } catch (...) { return false; }
    };
    out.valid = get("a", out.a) && get("b", out.b) && get("c", out.c);
    return out;
  }
};

struct AlignmentMetrics {
  bool ok{false}; double surface_rmse_m{1e9}; double inlier_ratio{0.0};
  double struct_inlier_ratio{0.0}; double ray_penetration_ratio{1.0};
  double z_err_m{0.0}; double tilt_deg{0.0}; double degeneracy_ratio{1.0};
  Eigen::Vector2d degenerate_axis{Eigen::Vector2d::Zero()}; std::string reason;
};

inline double wrapAngle(double a) {
  while (a > M_PI) a -= 2*M_PI;
  while (a <= -M_PI) a += 2*M_PI;
  return a;
}
}  // namespace n01_fast_lio_loc
