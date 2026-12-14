#!/usr/bin/env python3
"""Apply the small N-01 isolation patch to the pinned upstream FAST-LIO2 ROS 2 source.

The upstream source is fetched separately; no FAST-LIO implementation code is
copied into hivecore-navigation. This patch only parameterizes frame IDs and
makes the upstream TF broadcaster opt-in (OFF by default).
"""
import argparse
from pathlib import Path
import subprocess
import sys

PIN = "cc3c9e8b1469b33b8072764d6db2348ed6dc597f"
MARKER = "// N01_FAST_LIO_ISOLATION_PATCH_V2"
LEGACY_MARKER = "// N01_FAST_LIO_ISOLATION_PATCH_V1"
LIVE_MARKER = "// N01_LIVE_POINTCLOUD2_COMPAT_V1"


def replace_exact(text: str, old: str, new: str, expected: int) -> str:
    count = text.count(old)
    if count != expected:
        raise RuntimeError(
            "Upstream source contract changed: expected %d occurrence(s), found %d for %r"
            % (expected, count, old)
        )
    return text.replace(old, new)


MID360_HANDLER = r'''void Preprocess::mid360_handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();

  pcl::PointCloud<livox_ros::LivoxPointXyzrtl> pl_orig;
  pcl::fromROSMsg(*msg, pl_orig);
  int plsize = pl_orig.points.size();
  if (plsize == 0)
    return;
  pl_surf.reserve(plsize);

  double t0 = pl_orig.points[0].timestamp;
  for (int i = 0; i < plsize; ++i)
  {
    if (pl_orig.points[i].timestamp > 0.0 && (t0 <= 0.0 || pl_orig.points[i].timestamp < t0))
      t0 = pl_orig.points[i].timestamp;
  }
  const bool has_ts = (t0 > 0.0);
  const double ts_to_ms = static_cast<double>(time_unit_scale);
  given_offset_time = has_ts;

  uint valid_num = 0;
  const uint filter_stride = static_cast<uint>(std::max(1, point_filter_num));
  for (int i = 0; i < plsize; ++i)
  {
    const auto &src = pl_orig.points[i];
    const uint8_t tag = src.tag;
    if (filter_livox_tag && (((tag & 0x0C) != 0) || ((tag & 0x03) >= 2)))
      continue;
    if ((tag & 0x30) != 0x00 && (tag & 0x30) != 0x10)
      continue;
    valid_num++;
    if (valid_num % filter_stride != 0)
      continue;
    const float px = src.x;
    const float py = src.y;
    const float pz = src.z;
    if (!azimuth_allowed(px, py))
      continue;
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz))
      continue;
    const double r2 = double(px) * px + double(py) * py + double(pz) * pz;
    if (r2 <= (blind * blind) || (max_range > 0.0 && r2 > (max_range * max_range)))
      continue;
    if (self_box_en &&
        px >= self_box_min[0] && px <= self_box_max[0] &&
        py >= self_box_min[1] && py <= self_box_max[1] &&
        pz >= self_box_min[2] && pz <= self_box_max[2])
      continue;

    PointType added_pt;
    added_pt.normal_x = 0;
    added_pt.normal_y = 0;
    added_pt.normal_z = 0;
    added_pt.x = px;
    added_pt.y = py;
    added_pt.z = pz;
    added_pt.intensity = src.intensity;
    if (has_ts && src.timestamp >= t0)
      added_pt.curvature = static_cast<float>((src.timestamp - t0) * ts_to_ms);
    else
    {
      const double scan_ms = 1000.0 / std::max(1, SCAN_RATE);
      added_pt.curvature = static_cast<float>((scan_ms * i) / std::max(1, plsize - 1));
    }
    pl_surf.push_back(std::move(added_pt));
  }
  std::stable_sort(pl_surf.points.begin(), pl_surf.points.end(),
                   [](const PointType &a, const PointType &b) {
                     return a.curvature < b.curvature;
                   });
}

'''


def replace_section(text: str, start: str, end: str, replacement: str) -> str:
    begin = text.find(start)
    finish = text.find(end, begin + len(start)) if begin >= 0 else -1
    if begin < 0 or finish < 0:
        raise RuntimeError("Upstream source contract changed around %r / %r" % (start, end))
    return text[:begin] + replacement + text[finish:]


def apply_live_compat(root: Path, check: bool) -> int:
    header_path = root / "src" / "preprocess.h"
    preprocess_path = root / "src" / "preprocess.cpp"
    mapping_path = root / "src" / "laserMapping.cpp"
    imu_path = root / "src" / "IMU_Processing.hpp"
    header = header_path.read_text(encoding="utf-8")
    preprocess = preprocess_path.read_text(encoding="utf-8")
    mapping = mapping_path.read_text(encoding="utf-8")
    imu = imu_path.read_text(encoding="utf-8")
    required = (
        "double timestamp", "src.timestamp - t0", "std::stable_sort",
        "preprocess.max_range", "preprocess.filter_livox_tag",
        "preprocess.self_box_en", "preprocess.azimuth_filter_en",
        "azimuth_allowed", "rclcpp::SensorDataQoS(), imu_cbk",
        "bool save_to_pcd()", "_exit(0)",
        "Map is empty or PCD write failed", "map saved to ",
        "Eigen::Quaterniond::FromTwoVectors", "g_unit, V3D(0.0, 0.0, 1.0)",
        "init_state.grav = S2(V3D(0.0, 0.0, -G_m_s2))",
    )
    joined = header + preprocess + mapping + imu
    if LIVE_MARKER in header:
        missing = [item for item in required if item not in joined]
        if missing:
            raise RuntimeError("FAST-LIO live compatibility patch is partial: %r" % missing)
        print("FAST-LIO2 live PointCloud2 compatibility patch already present.")
        return 0
    if check:
        print("FAST-LIO2 live PointCloud2 compatibility patch is NOT applied.", file=sys.stderr)
        return 1

    header = replace_exact(
        header,
        "namespace livox_ros\n{\ntypedef struct {\n"
        "  float x;            /**< X axis, Unit:m */\n"
        "  float y;            /**< Y axis, Unit:m */\n"
        "  float z;            /**< Z axis, Unit:m */\n"
        "  float reflectivity; /**< Reflectivity   */\n"
        "  uint8_t tag;        /**< Livox point tag   */\n"
        "  uint8_t line;       /**< Laser line id     */\n"
        "} LivoxPointXyzrtl;",
        "namespace livox_ros\n{\n" + LIVE_MARKER + "\n"
        "typedef struct {\n"
        "  float x;            /**< X axis, Unit:m */\n"
        "  float y;            /**< Y axis, Unit:m */\n"
        "  float z;            /**< Z axis, Unit:m */\n"
        "  float intensity;    /**< Reflectivity / intensity */\n"
        "  uint8_t tag;        /**< Livox point tag   */\n"
        "  uint8_t line;       /**< Laser line id     */\n"
        "  double timestamp;   /**< Per-point timestamp (ns) */\n"
        "} LivoxPointXyzrtl;",
        1,
    )
    header = replace_exact(
        header,
        "    (float, reflectivity, reflectivity)\n"
        "    (uint8_t, tag, tag)\n"
        "    (uint8_t, line, line)\n",
        "    (float, intensity, intensity)\n"
        "    (uint8_t, tag, tag)\n"
        "    (uint8_t, line, line)\n"
        "    (double, timestamp, timestamp)\n",
        1,
    )
    header = replace_exact(
        header, "  double blind;\n  bool feature_enabled, given_offset_time;",
        "  double blind;\n"
        "  double max_range = 20.0;\n"
        "  bool filter_livox_tag = false;\n"
        "  bool self_box_en = false;\n"
        "  double self_box_min[3] = {-0.80, -0.50, -0.45};\n"
        "  double self_box_max[3] = {0.21, 0.50, 1.85};\n"
        "  bool azimuth_filter_en = false;\n"
        "  double azimuth_min_deg = -165.0;\n"
        "  double azimuth_max_deg = 165.0;\n"
        "  bool feature_enabled, given_offset_time;",
        1,
    )
    header = replace_exact(
        header, "private:\n  void avia_handler(",
        "private:\n  bool azimuth_allowed(float x, float y) const;\n"
        "  void avia_handler(", 1)
    preprocess = replace_exact(
        preprocess, "#include <pcl/common/common.h>\n\n#include <cmath>",
        "#include <pcl/common/common.h>\n\n#include <algorithm>\n#include <cmath>", 1)
    preprocess = replace_exact(
        preprocess,
        "  point_filter_num = pfilt_num;\n}\n\nvoid Preprocess::process(",
        "  point_filter_num = pfilt_num;\n}\n\n"
        "bool Preprocess::azimuth_allowed(float x, float y) const\n"
        "{\n"
        "  if (!azimuth_filter_en)\n"
        "    return true;\n"
        "  const double azimuth_deg = std::atan2(y, x) * 180.0 / M_PI;\n"
        "  if (azimuth_min_deg <= azimuth_max_deg)\n"
        "    return azimuth_deg >= azimuth_min_deg && azimuth_deg <= azimuth_max_deg;\n"
        "  return azimuth_deg >= azimuth_min_deg || azimuth_deg <= azimuth_max_deg;\n"
        "}\n\nvoid Preprocess::process(", 1)
    preprocess = replace_exact(
        preprocess,
        "          ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))\n"
        "      {\n        pl_full[i].x = msg->points[i].x;",
        "          ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))\n"
        "      {\n"
        "        if (!azimuth_allowed(msg->points[i].x, msg->points[i].y))\n"
        "          continue;\n"
        "        pl_full[i].x = msg->points[i].x;", 1)
    preprocess = replace_exact(
        preprocess,
        "          ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))\n"
        "      {\n        valid_num++;",
        "          ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))\n"
        "      {\n"
        "        if (!azimuth_allowed(msg->points[i].x, msg->points[i].y))\n"
        "          continue;\n"
        "        valid_num++;", 1)
    preprocess = replace_section(
        preprocess, "void Preprocess::mid360_handler(",
        "void Preprocess::default_handler(", MID360_HANDLER)

    mapping = replace_exact(
        mapping, 'this->declare_parameter<double>("preprocess.blind", 0.01);',
        'this->declare_parameter<double>("preprocess.blind", 0.01);\n'
        '        this->declare_parameter<double>("preprocess.max_range", 20.0);\n'
        '        this->declare_parameter<bool>("preprocess.filter_livox_tag", false);\n'
        '        this->declare_parameter<bool>("preprocess.self_box_en", false);\n'
        '        this->declare_parameter<vector<double>>("preprocess.self_box_min", vector<double>{-0.80, -0.50, -0.45});\n'
        '        this->declare_parameter<vector<double>>("preprocess.self_box_max", vector<double>{0.21, 0.50, 1.85});\n'
        '        this->declare_parameter<bool>("preprocess.azimuth_filter_en", false);\n'
        '        this->declare_parameter<double>("preprocess.azimuth_min_deg", -165.0);\n'
        '        this->declare_parameter<double>("preprocess.azimuth_max_deg", 165.0);', 1)
    mapping = replace_exact(
        mapping, 'this->declare_parameter<float>("mapping.det_range", 300.);',
        'this->declare_parameter<float>("mapping.det_range", 20.0);', 1)
    mapping = replace_exact(
        mapping, 'this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);',
        'this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);\n'
        '        this->get_parameter_or<double>("preprocess.max_range", p_pre->max_range, 20.0);\n'
        '        this->get_parameter_or<bool>("preprocess.filter_livox_tag", p_pre->filter_livox_tag, false);\n'
        '        this->get_parameter_or<bool>("preprocess.self_box_en", p_pre->self_box_en, false);\n'
        '        vector<double> self_box_min_vec, self_box_max_vec;\n'
        '        this->get_parameter_or<vector<double>>("preprocess.self_box_min", self_box_min_vec, vector<double>{-0.80, -0.50, -0.45});\n'
        '        this->get_parameter_or<vector<double>>("preprocess.self_box_max", self_box_max_vec, vector<double>{0.21, 0.50, 1.85});\n'
        '        this->get_parameter_or<bool>("preprocess.azimuth_filter_en", p_pre->azimuth_filter_en, false);\n'
        '        this->get_parameter_or<double>("preprocess.azimuth_min_deg", p_pre->azimuth_min_deg, -165.0);\n'
        '        this->get_parameter_or<double>("preprocess.azimuth_max_deg", p_pre->azimuth_max_deg, 165.0);\n'
        '        if (self_box_min_vec.size() == 3 && self_box_max_vec.size() == 3)\n'
        '        {\n'
        '          for (int k = 0; k < 3; ++k)\n'
        '          {\n'
        '            p_pre->self_box_min[k] = self_box_min_vec[k];\n'
        '            p_pre->self_box_max[k] = self_box_max_vec[k];\n'
        '          }\n'
        '        }', 1)
    mapping = replace_exact(
        mapping, 'this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);',
        'this->get_parameter_or<float>("mapping.det_range",DET_RANGE,20.0f);', 1)
    mapping = replace_exact(
        mapping,
        "void save_to_pcd()\n{\n    pcl::PCDWriter pcd_writer;\n"
        "    pcd_writer.writeBinary(map_file_path, *pcl_wait_pub);\n}",
        "bool save_to_pcd()\n{\n"
        "    if (map_file_path.empty() || pcl_wait_pub->empty())\n"
        "        return false;\n"
        "    pcl::PCDWriter pcd_writer;\n"
        "    return pcd_writer.writeBinary(map_file_path, *pcl_wait_pub) == 0;\n}", 1)
    mapping = replace_exact(
        mapping,
        '            save_to_pcd();\n            res->success = true;\n'
        '            res->message = "Map saved.";',
        '            res->success = save_to_pcd();\n'
        '            res->message = res->success ? "Map saved to " + map_file_path\n'
        '                                        : "Map is empty or PCD write failed: " + map_file_path;', 1)
    old_shutdown = '''    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }'''
    new_shutdown = '''    if (pcd_save_en && !map_file_path.empty())
    {
        if (save_to_pcd())
            cout << "map saved to " << map_file_path << endl;
        else
            cerr << "map save skipped/failed (empty map or write error): "
                 << map_file_path << endl;
    }'''
    mapping = replace_exact(mapping, old_shutdown, new_shutdown, 1)

    mapping = replace_exact(
        mapping,
        "sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, imu_cbk);",
        "sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>("
        "imu_topic, rclcpp::SensorDataQoS(), imu_cbk);", 1)
    mapping = replace_exact(
        mapping, "    return 0;\n}",
        "    std::fflush(stdout);\n"
        "    std::fflush(stderr);\n"
        "    // Avoid upstream ikd-tree global static destructor SIGSEGV on SIGINT exit.\n"
        "    _exit(0);\n}", 1)

    imu = replace_exact(
        imu,
        "  init_state.grav = S2(- mean_acc / mean_acc.norm() * G_m_s2);\n  \n"
        "  //state_inout.rot = Eye3d; // Exp(mean_acc.cross(V3D(0, 0, -1 / scale_gravity)));",
        "  if (mean_acc.norm() > 1e-6)\n"
        "  {\n"
        "    const V3D g_unit = mean_acc / mean_acc.norm();\n"
        "    const Eigen::Quaterniond q_level = Eigen::Quaterniond::FromTwoVectors(\n"
        "        g_unit, V3D(0.0, 0.0, 1.0));\n"
        "    init_state.rot = q_level.toRotationMatrix();\n"
        "    init_state.grav = S2(V3D(0.0, 0.0, -G_m_s2));\n"
        "  }\n"
        "  else\n"
        "  {\n"
        "    init_state.rot = Eye3d;\n"
        "    init_state.grav = S2(V3D(0.0, 0.0, -G_m_s2));\n"
        "  }", 1)

    for path, content in ((header_path, header), (preprocess_path, preprocess),
                          (mapping_path, mapping), (imu_path, imu)):
        tmp = path.with_suffix(path.suffix + ".n01.tmp")
        tmp.write_text(content, encoding="utf-8")
        tmp.replace(path)
    print("FAST-LIO2 live PointCloud2 compatibility patch applied.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", default="src/third_party/FAST_LIO")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()

    root = Path(args.source).expanduser().resolve()
    cpp = root / "src" / "laserMapping.cpp"
    if not cpp.is_file():
        print("FAST-LIO source not found: %s" % cpp, file=sys.stderr)
        return 2
    try:
        head = subprocess.check_output(
            ["git", "-C", str(root), "rev-parse", "HEAD"], text=True
        ).strip()
    except (OSError, subprocess.CalledProcessError) as exc:
        print("FAST-LIO source must be a Git checkout: %s" % exc, file=sys.stderr)
        return 2
    if head != PIN:
        print("Refusing unpinned FAST-LIO source: expected %s, got %s" % (PIN, head),
              file=sys.stderr)
        return 2

    source = cpp.read_text(encoding="utf-8")
    required = (
        MARKER,
        'common.map_frame_id',
        'common.imu_frame_id',
        'common.publish_tf',
        'if (n01_publish_tf) tf_br->sendTransform(trans);',
        'if (n01_publish_tf) {\n            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);\n        }',
        'odomAftMapped.header.frame_id = n01_map_frame_id;',
        'odomAftMapped.child_frame_id = n01_imu_frame_id;',
    )
    if MARKER in source:
        missing = [item for item in required if item not in source]
        if missing:
            print("FAST-LIO N-01 patch is partial/corrupt: %r" % missing, file=sys.stderr)
            return 2
        print("FAST-LIO2 N-01 isolation patch already present; no changes.")
        return apply_live_compat(root, args.check)

    # Upgrade a checkout that received patch V1 before the /tf publisher
    # itself was made conditional.
    if LEGACY_MARKER in source:
        if args.check:
            print("FAST-LIO2 N-01 patch V1 found; V2 broadcaster isolation is pending.")
            return 1
        patched = replace_exact(
            source,
            "tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);",
            "if (n01_publish_tf) {\n"
            "            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);\n"
            "        }",
            1,
        ).replace(LEGACY_MARKER, MARKER, 1)
        if any(item not in patched for item in required):
            raise RuntimeError("V1-to-V2 upgrade verification failed.")
        tmp = cpp.with_suffix(".cpp.n01.tmp")
        tmp.write_text(patched, encoding="utf-8")
        tmp.replace(cpp)
        print("FAST-LIO2 N-01 isolation patch upgraded to V2; /tf publisher is not created by default.")
        return apply_live_compat(root, args.check)

    if args.check:
        print("FAST-LIO2 N-01 isolation patch is NOT applied.", file=sys.stderr)
        return 1

    patched = source
    patched = replace_exact(
        patched,
        "string map_file_path, lid_topic, imu_topic;",
        "string map_file_path, lid_topic, imu_topic;\n"
        'string n01_map_frame_id = "n01_fast_lio_map";\n'
        'string n01_imu_frame_id = "imu_link";\n'
        "bool n01_publish_tf = false;\n"
        + MARKER,
        1,
    )
    patched = replace_exact(
        patched,
        'this->declare_parameter<string>("common.imu_topic", "/livox/imu");',
        'this->declare_parameter<string>("common.imu_topic", "/livox/imu");\n'
        '        this->declare_parameter<string>("common.map_frame_id", "n01_fast_lio_map");\n'
        '        this->declare_parameter<string>("common.imu_frame_id", "imu_link");\n'
        '        this->declare_parameter<bool>("common.publish_tf", false);',
        1,
    )
    patched = replace_exact(
        patched,
        'this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");',
        'this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");\n'
        '        this->get_parameter_or<string>("common.map_frame_id", n01_map_frame_id, "n01_fast_lio_map");\n'
        '        this->get_parameter_or<string>("common.imu_frame_id", n01_imu_frame_id, "imu_link");\n'
        '        this->get_parameter_or<bool>("common.publish_tf", n01_publish_tf, false);',
        1,
    )

    # Keep the FAST-LIO frame tree private and prevent it from competing with
    # the vendor SLAM / Hive2 motion TF authorities.
    patched = replace_exact(
        patched, 'laserCloudmsg.header.frame_id = "camera_init";',
        "laserCloudmsg.header.frame_id = n01_map_frame_id;", 2)
    patched = replace_exact(
        patched, 'laserCloudFullRes3.header.frame_id = "camera_init";',
        "laserCloudFullRes3.header.frame_id = n01_map_frame_id;", 1)
    patched = replace_exact(
        patched, 'odomAftMapped.header.frame_id = "camera_init";',
        "odomAftMapped.header.frame_id = n01_map_frame_id;", 1)
    patched = replace_exact(
        patched, 'trans.header.frame_id = "camera_init";',
        "trans.header.frame_id = n01_map_frame_id;", 1)
    patched = replace_exact(
        patched, 'msg_body_pose.header.frame_id = "camera_init";',
        "msg_body_pose.header.frame_id = n01_map_frame_id;", 1)
    patched = replace_exact(
        patched, 'path.header.frame_id ="camera_init";',
        "path.header.frame_id = n01_map_frame_id;", 1)
    patched = replace_exact(
        patched, 'laserCloudmsg.header.frame_id = "body";',
        "laserCloudmsg.header.frame_id = n01_imu_frame_id;", 1)
    patched = replace_exact(
        patched, 'odomAftMapped.child_frame_id = "body";',
        "odomAftMapped.child_frame_id = n01_imu_frame_id;", 1)
    patched = replace_exact(
        patched, 'trans.child_frame_id = "body";',
        "trans.child_frame_id = n01_imu_frame_id;", 1)
    patched = replace_exact(
        patched, "tf_br->sendTransform(trans);",
        "if (n01_publish_tf) tf_br->sendTransform(trans);", 1)
    patched = replace_exact(
        patched,
        "tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);",
        "if (n01_publish_tf) {\n"
        "            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);\n"
        "        }",
        1,
    )

    if any(item not in patched for item in required):
        raise RuntimeError("Post-patch verification failed; source was not written.")
    tmp = cpp.with_suffix(".cpp.n01.tmp")
    tmp.write_text(patched, encoding="utf-8")
    tmp.replace(cpp)
    print("FAST-LIO2 N-01 isolation patch applied.")
    print("  private map frame: n01_fast_lio_map")
    print("  IMU body frame: imu_link")
    print("  FAST-LIO TF broadcaster and /tf publisher: not created by default")
    print("  vendor SLAM topics and source files: untouched")
    return apply_live_compat(root, args.check)


if __name__ == "__main__":
    raise SystemExit(main())
