#!/usr/bin/env python3
"""为 /home/rc/lio_ws/src/FAST_LIO_ROS2 接入预处理包络盒与冻结模式 /Laser_map 清理补丁。

改动范围：
1. src/preprocess.h & src/preprocess.cpp：
   - 新增基于 base_link 刚性外参（R_base_lidar, t_base_lidar）的轴对齐三维包络盒过滤：
     * 常驻车体包络盒 body_box（过滤跟车动的车架、支架、夹爪等）；
     * 按需抱石包络盒 block_box（仅 carrying_block=true 时开启，放下后关闭，不误滤车外地石/石塔）；
   - 默认 envelope_enable=false，100% 兼容原有扫图与旧入口；
   - 在 avia_handler（CustomMsg 双分支）与 mid360_handler（PointCloud2）源头直接过滤。
2. src/laserMapping.cpp：
   - 声明并读取 envelope.{enable,lidar_pos,lidar_rpy_deg,body_box,carrying_block,block_box} 参数；
   - 注册 add_on_set_parameters_callback，支持运行期在 mtx_buffer 锁保护下原子热更新抱石状态与包络盒高度；
   - 在 map_publish_callback 中，当 freeze_prior_map=true（看图定位模式）时停止向 /Laser_map 累加实时帧，
     避免与冻结先验底图 /prior_pcd_map 叠加产生历史拖尾。
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


def patch_preprocess_h(text: str) -> str:
    if 'is_in_envelope_box' in text:
        return text

    anchor_inc = '#include <livox_ros_driver2/msg/custom_msg.hpp>'
    patch_inc = anchor_inc + '\n#include <array>\n#include <cmath>\n#include <vector>'
    if anchor_inc not in text:
        raise RuntimeError('preprocess.h 找不到 include 锚点')
    text = text.replace(anchor_inc, patch_inc, 1)

    anchor_pub = '  bool feature_enabled, given_offset_time;'
    patch_pub = (
        anchor_pub
        + """
  // 包络盒过滤（base_link 水平车体系，默认关闭兼容旧扫图）
  bool envelope_enable = false;
  bool carrying_block = false;
  bool body_box_valid = false;
  bool block_box_valid = false;
  std::array<double, 9> env_rot = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  std::array<double, 3> env_trans = {0.0, 0.0, 0.0};
  std::array<double, 6> body_box = {-0.41, 0.365, -0.44, 0.32, 0.02, 0.73};
  std::array<double, 6> block_box = {-0.21, 0.21, -0.69, -0.27, 0.03, 0.45};
  size_t last_cropped_count = 0;

  void set_envelope_extrinsic(const std::vector<double> &pos, const std::vector<double> &rpy_deg);
  bool set_envelope_box(const std::vector<double> &bounds, bool is_block);
  bool is_in_envelope_box(float x, float y, float z) const;"""
    )
    if anchor_pub not in text:
        raise RuntimeError('preprocess.h 找不到 feature_enabled 锚点')
    text = text.replace(anchor_pub, patch_pub, 1)
    return text


def patch_preprocess_cpp(text: str) -> str:
    if 'Preprocess::is_in_envelope_box' in text:
        return text

    anchor_set = """void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num)
{
  feature_enabled = feat_en;
  lidar_type = lid_type;
  blind = bld;
  point_filter_num = pfilt_num;
}"""
    patch_set = (
        anchor_set
        + """

void Preprocess::set_envelope_extrinsic(const std::vector<double> &pos, const std::vector<double> &rpy_deg)
{
  if (pos.size() == 3)
  {
    env_trans = {pos[0], pos[1], pos[2]};
  }
  double r = (rpy_deg.size() == 3) ? rpy_deg[0] * M_PI / 180.0 : 0.0;
  double p = (rpy_deg.size() == 3) ? rpy_deg[1] * M_PI / 180.0 : 0.0;
  double y = (rpy_deg.size() == 3) ? rpy_deg[2] * M_PI / 180.0 : 0.0;
  // Z-Y-X 欧拉角：R_base_lidar = Rz(yaw) * Ry(pitch) * Rx(roll)
  const double cr = std::cos(r), sr = std::sin(r);
  const double cp = std::cos(p), sp = std::sin(p);
  const double cy = std::cos(y), sy = std::sin(y);
  env_rot = {
      cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
      sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
      -sp,     cp * sr,                cp * cr};
}

bool Preprocess::set_envelope_box(const std::vector<double> &bounds, bool is_block)
{
  if (bounds.empty())
  {
    if (is_block)
      block_box_valid = false;
    else
      body_box_valid = false;
    return true;
  }
  if (bounds.size() != 6)
    return false;
  for (double v : bounds)
  {
    if (!std::isfinite(v))
      return false;
  }
  if (bounds[0] > bounds[1] || bounds[2] > bounds[3] || bounds[4] > bounds[5])
    return false;
  std::array<double, 6> box = {bounds[0], bounds[1], bounds[2], bounds[3], bounds[4], bounds[5]};
  if (is_block)
  {
    block_box = box;
    block_box_valid = true;
  }
  else
  {
    body_box = box;
    body_box_valid = true;
  }
  return true;
}

bool Preprocess::is_in_envelope_box(float x, float y, float z) const
{
  if (!envelope_enable)
    return false;
  if (!body_box_valid && !(carrying_block && block_box_valid))
    return false;
  const double bx = env_rot[0] * x + env_rot[1] * y + env_rot[2] * z + env_trans[0];
  const double by = env_rot[3] * x + env_rot[4] * y + env_rot[5] * z + env_trans[1];
  const double bz = env_rot[6] * x + env_rot[7] * y + env_rot[8] * z + env_trans[2];
  if (body_box_valid &&
      bx >= body_box[0] && bx <= body_box[1] &&
      by >= body_box[2] && by <= body_box[3] &&
      bz >= body_box[4] && bz <= body_box[5])
  {
    return true;
  }
  if (carrying_block && block_box_valid &&
      bx >= block_box[0] && bx <= block_box[1] &&
      by >= block_box[2] && by <= block_box[3] &&
      bz >= block_box[4] && bz <= block_box[5])
  {
    return true;
  }
  return false;
}"""
    )
    if anchor_set not in text:
        raise RuntimeError('preprocess.cpp 找不到 Preprocess::set 锚点')
    text = text.replace(anchor_set, patch_set, 1)

    # avia_handler 入口清零计数
    anchor_avia_start = """void Preprocess::avia_handler(const livox_ros_driver2::msg::CustomMsg::UniquePtr &msg)
{
  pl_surf.clear();"""
    patch_avia_start = """void Preprocess::avia_handler(const livox_ros_driver2::msg::CustomMsg::UniquePtr &msg)
{
  last_cropped_count = 0;
  pl_surf.clear();"""
    if anchor_avia_start not in text:
        raise RuntimeError('preprocess.cpp 找不到 avia_handler 入口锚点')
    text = text.replace(anchor_avia_start, patch_avia_start, 1)

    # avia_handler feature_enabled == true 分支
    anchor_avia_feat = """        if ((abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) || (abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
            (abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7))
        {
          pl_buff[msg->points[i].line].push_back(pl_full[i]);
        }"""
    patch_avia_feat = """        if ((abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) || (abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
            (abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7))
        {
          if (is_in_envelope_box(pl_full[i].x, pl_full[i].y, pl_full[i].z))
          {
            last_cropped_count++;
          }
          else
          {
            pl_buff[msg->points[i].line].push_back(pl_full[i]);
          }
        }"""
    if anchor_avia_feat not in text:
        raise RuntimeError('preprocess.cpp 找不到 avia_handler feature 分支锚点')
    text = text.replace(anchor_avia_feat, patch_avia_feat, 1)

    # avia_handler feature_enabled == false 分支（MID-360 常用路径）
    anchor_avia_surf = """          if(((abs(pl_full[i].x - pl_full[i-1].x) > 1e-7)
              || (abs(pl_full[i].y - pl_full[i-1].y) > 1e-7)
              || (abs(pl_full[i].z - pl_full[i-1].z) > 1e-7))
              && (pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z > (blind * blind)))
          {
            pl_surf.push_back(pl_full[i]);
          }"""
    patch_avia_surf = """          if(((abs(pl_full[i].x - pl_full[i-1].x) > 1e-7)
              || (abs(pl_full[i].y - pl_full[i-1].y) > 1e-7)
              || (abs(pl_full[i].z - pl_full[i-1].z) > 1e-7))
              && (pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z > (blind * blind)))
          {
            if (is_in_envelope_box(pl_full[i].x, pl_full[i].y, pl_full[i].z))
            {
              last_cropped_count++;
            }
            else
            {
              pl_surf.push_back(pl_full[i]);
            }
          }"""
    if anchor_avia_surf not in text:
        raise RuntimeError('preprocess.cpp 找不到 avia_handler 非特征分支锚点')
    text = text.replace(anchor_avia_surf, patch_avia_surf, 1)

    # mid360_handler（PointCloud2 路径兼容）
    anchor_mid_start = """void Preprocess::mid360_handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg)
{
  pl_surf.clear();"""
    patch_mid_start = """void Preprocess::mid360_handler(const sensor_msgs::msg::PointCloud2::UniquePtr &msg)
{
  last_cropped_count = 0;
  pl_surf.clear();"""
    if anchor_mid_start not in text:
        raise RuntimeError('preprocess.cpp 找不到 mid360_handler 入口锚点')
    text = text.replace(anchor_mid_start, patch_mid_start, 1)

    anchor_mid_push = """    if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind))
    {
      pl_surf.push_back(std::move(added_pt));
    }"""
    patch_mid_push = """    if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind))
    {
      if (is_in_envelope_box(added_pt.x, added_pt.y, added_pt.z))
      {
        last_cropped_count++;
      }
      else
      {
        pl_surf.push_back(std::move(added_pt));
      }
    }"""
    if anchor_mid_push not in text:
        raise RuntimeError('preprocess.cpp 找不到 mid360_handler push_back 锚点')
    text = text.replace(anchor_mid_push, patch_mid_push, 1)

    return text


def patch_laser_mapping_cpp(text: str) -> str:
    if 'envelope.carrying_block' in text:
        return text

    # 1. 头文件补齐 SetParametersResult
    anchor_inc = '#include <rclcpp/rclcpp.hpp>'
    patch_inc = anchor_inc + '\n#include <rcl_interfaces/msg/set_parameters_result.hpp>'
    if anchor_inc not in text:
        raise RuntimeError('laserMapping.cpp 找不到 rclcpp include 锚点')
    text = text.replace(anchor_inc, patch_inc, 1)

    # 2. 参数声明
    anchor_decl = '        this->declare_parameter<vector<double>>("prior.init_quat", vector<double>{0.0, 0.0, 0.0, 1.0});'
    patch_decl = anchor_decl + """
        this->declare_parameter<bool>("envelope.enable", false);
        this->declare_parameter<vector<double>>("envelope.lidar_pos", vector<double>{0.0, 0.0, 0.0});
        this->declare_parameter<vector<double>>("envelope.lidar_rpy_deg", vector<double>{0.0, 0.0, 0.0});
        this->declare_parameter<vector<double>>("envelope.body_box", vector<double>{-0.41, 0.365, -0.44, 0.32, 0.02, 0.73});
        this->declare_parameter<bool>("envelope.carrying_block", false);
        this->declare_parameter<vector<double>>("envelope.block_box", vector<double>{-0.21, 0.21, -0.69, -0.27, 0.03, 0.45});"""
    if anchor_decl not in text:
        raise RuntimeError('laserMapping.cpp 找不到 prior.init_quat 声明锚点')
    text = text.replace(anchor_decl, patch_decl, 1)

    # 3. 参数读取与初始化
    anchor_get = '        this->get_parameter_or<vector<double>>("prior.init_quat", prior_init_quat, vector<double>{0.0, 0.0, 0.0, 1.0});'
    patch_get = anchor_get + """
        this->get_parameter_or<bool>("envelope.enable", p_pre->envelope_enable, false);
        this->get_parameter_or<vector<double>>("envelope.lidar_pos", env_lidar_pos_, vector<double>{0.0, 0.0, 0.0});
        this->get_parameter_or<vector<double>>("envelope.lidar_rpy_deg", env_lidar_rpy_deg_, vector<double>{0.0, 0.0, 0.0});
        vector<double> init_body_box, init_block_box;
        this->get_parameter_or<vector<double>>("envelope.body_box", init_body_box, vector<double>{-0.41, 0.365, -0.44, 0.32, 0.02, 0.73});
        this->get_parameter_or<bool>("envelope.carrying_block", p_pre->carrying_block, false);
        this->get_parameter_or<vector<double>>("envelope.block_box", init_block_box, vector<double>{-0.21, 0.21, -0.69, -0.27, 0.03, 0.45});
        p_pre->set_envelope_extrinsic(env_lidar_pos_, env_lidar_rpy_deg_);
        if (!p_pre->set_envelope_box(init_body_box, false))
            RCLCPP_WARN(this->get_logger(), "Invalid initial envelope.body_box; disabled body_box crop.");
        if (!p_pre->set_envelope_box(init_block_box, true))
            RCLCPP_WARN(this->get_logger(), "Invalid initial envelope.block_box; disabled block_box crop.");
        if (p_pre->envelope_enable)
        {
            RCLCPP_INFO(this->get_logger(),
                        "Preprocess envelope crop enabled: lidar=(%.3f,%.3f,%.3f) rpy=(%.1f,%.1f,%.1f)deg carrying_block=%s",
                        env_lidar_pos_.size() == 3 ? env_lidar_pos_[0] : 0.0,
                        env_lidar_pos_.size() == 3 ? env_lidar_pos_[1] : 0.0,
                        env_lidar_pos_.size() == 3 ? env_lidar_pos_[2] : 0.0,
                        env_lidar_rpy_deg_.size() == 3 ? env_lidar_rpy_deg_[0] : 0.0,
                        env_lidar_rpy_deg_.size() == 3 ? env_lidar_rpy_deg_[1] : 0.0,
                        env_lidar_rpy_deg_.size() == 3 ? env_lidar_rpy_deg_[2] : 0.0,
                        p_pre->carrying_block ? "true" : "false");
        }"""
    if anchor_get not in text:
        raise RuntimeError('laserMapping.cpp 找不到 prior.init_quat 读取锚点')
    text = text.replace(anchor_get, patch_get, 1)

    # 4. 注册动态参数热更新回调
    anchor_srv = '        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save", std::bind(&LaserMappingNode::map_save_callback, this, std::placeholders::_1, std::placeholders::_2));'
    patch_srv = anchor_srv + """
        param_cb_handle_ = this->add_on_set_parameters_callback(
            std::bind(&LaserMappingNode::on_parameters_set, this, std::placeholders::_1));"""
    if anchor_srv not in text:
        raise RuntimeError('laserMapping.cpp 找不到 map_save_srv_ 锚点')
    text = text.replace(anchor_srv, patch_srv, 1)

    # 5. 冻结先验图（看图模式）下停止向 /Laser_map 累加实时扫描，避免历史拖尾；补充参数热更新回调实现
    anchor_map_cb = """    void map_publish_callback()
    {
        if (map_pub_en) publish_map(pubLaserCloudMap_);
    }"""
    patch_map_cb = """    void map_publish_callback()
    {
        if (map_pub_en && !freeze_prior_map) publish_map(pubLaserCloudMap_);
    }

    rcl_interfaces::msg::SetParametersResult on_parameters_set(const std::vector<rclcpp::Parameter> &params)
    {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;

        bool next_enable = p_pre->envelope_enable;
        bool next_carrying = p_pre->carrying_block;
        vector<double> next_pos = env_lidar_pos_;
        vector<double> next_rpy = env_lidar_rpy_deg_;
        bool update_ext = false;
        bool update_body = false;
        bool update_block = false;
        vector<double> next_body;
        vector<double> next_block;

        auto validate_vec3 = [](const vector<double> &v) -> bool {
            if (v.size() != 3) return false;
            for (double x : v) if (!std::isfinite(x)) return false;
            return true;
        };
        auto validate_box = [](const vector<double> &v) -> bool {
            if (v.empty()) return true;
            if (v.size() != 6) return false;
            for (double x : v) if (!std::isfinite(x)) return false;
            return v[0] <= v[1] && v[2] <= v[3] && v[4] <= v[5];
        };

        for (const auto &p : params)
        {
            const std::string &name = p.get_name();
            if (name == "envelope.enable")
            {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                    res.successful = false; res.reason = "envelope.enable must be bool"; return res;
                }
                next_enable = p.as_bool();
            }
            else if (name == "envelope.carrying_block")
            {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                    res.successful = false; res.reason = "envelope.carrying_block must be bool"; return res;
                }
                next_carrying = p.as_bool();
            }
            else if (name == "envelope.lidar_pos")
            {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    res.successful = false; res.reason = "envelope.lidar_pos must be double[]"; return res;
                }
                next_pos = p.as_double_array();
                if (!validate_vec3(next_pos)) {
                    res.successful = false; res.reason = "envelope.lidar_pos must have 3 finite values"; return res;
                }
                update_ext = true;
            }
            else if (name == "envelope.lidar_rpy_deg")
            {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    res.successful = false; res.reason = "envelope.lidar_rpy_deg must be double[]"; return res;
                }
                next_rpy = p.as_double_array();
                if (!validate_vec3(next_rpy)) {
                    res.successful = false; res.reason = "envelope.lidar_rpy_deg must have 3 finite values"; return res;
                }
                update_ext = true;
            }
            else if (name == "envelope.body_box")
            {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    res.successful = false; res.reason = "envelope.body_box must be double[]"; return res;
                }
                next_body = p.as_double_array();
                if (!validate_box(next_body)) {
                    res.successful = false; res.reason = "envelope.body_box must be empty or 6 finite [xmin,xmax,ymin,ymax,zmin,zmax]"; return res;
                }
                update_body = true;
            }
            else if (name == "envelope.block_box")
            {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    res.successful = false; res.reason = "envelope.block_box must be double[]"; return res;
                }
                next_block = p.as_double_array();
                if (!validate_box(next_block)) {
                    res.successful = false; res.reason = "envelope.block_box must be empty or 6 finite [xmin,xmax,ymin,ymax,zmin,zmax]"; return res;
                }
                update_block = true;
            }
        }

        const bool carry_changed = (next_carrying != p_pre->carrying_block);
        {
            std::lock_guard<std::mutex> lock(mtx_buffer);
            p_pre->envelope_enable = next_enable;
            p_pre->carrying_block = next_carrying;
            if (update_ext)
            {
                env_lidar_pos_ = next_pos;
                env_lidar_rpy_deg_ = next_rpy;
                p_pre->set_envelope_extrinsic(env_lidar_pos_, env_lidar_rpy_deg_);
            }
            if (update_body) p_pre->set_envelope_box(next_body, false);
            if (update_block) p_pre->set_envelope_box(next_block, true);
        }
        if (carry_changed || update_block)
        {
            RCLCPP_INFO(this->get_logger(),
                        "Envelope updated: enable=%s carrying_block=%s block_box=[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]",
                        p_pre->envelope_enable ? "true" : "false",
                        p_pre->carrying_block ? "true" : "false",
                        p_pre->block_box[0], p_pre->block_box[1],
                        p_pre->block_box[2], p_pre->block_box[3],
                        p_pre->block_box[4], p_pre->block_box[5]);
        }
        return res;
    }"""
    if anchor_map_cb not in text:
        raise RuntimeError('laserMapping.cpp 找不到 map_publish_callback 锚点')
    text = text.replace(anchor_map_cb, patch_map_cb, 1)

    # 6. 新增成员变量
    anchor_mem = '    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;'
    patch_mem = anchor_mem + """
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    vector<double> env_lidar_pos_ = {0.0, 0.0, 0.0};
    vector<double> env_lidar_rpy_deg_ = {0.0, 0.0, 0.0};"""
    if anchor_mem not in text:
        raise RuntimeError('laserMapping.cpp 找不到 map_save_srv_ 成员锚点')
    text = text.replace(anchor_mem, patch_mem, 1)

    return text


def apply_patch(src_dir: Path, dry_run: bool = False) -> None:
    files = {
        'preprocess.h': (src_dir / 'preprocess.h', patch_preprocess_h),
        'preprocess.cpp': (src_dir / 'preprocess.cpp', patch_preprocess_cpp),
        'laserMapping.cpp': (src_dir / 'laserMapping.cpp', patch_laser_mapping_cpp),
    }
    updated: dict[str, tuple[Path, str, bool]] = {}
    for name, (path, fn) in files.items():
        if not path.is_file():
            raise FileNotFoundError(f'找不到源文件：{path}')
        old = path.read_text(encoding='utf-8')
        new = fn(old)
        updated[name] = (path, new, new != old)

    for name, (path, new, changed) in updated.items():
        if not changed:
            print(f'[跳过] {name} 已包含包络盒补丁：{path}')
        elif dry_run:
            print(f'[预演] 将更新 {name}：{path}（{len(new)} 字节）')
        else:
            path.write_text(new, encoding='utf-8')
            print(f'[完成] 已写入 {name}：{path}')


def main() -> int:
    parser = argparse.ArgumentParser(description='为 FAST_LIO_ROS2 源码接入动态包络盒与冻结图 /Laser_map 清理补丁')
    parser.add_argument(
        '--src-dir',
        default='/home/rc/lio_ws/src/FAST_LIO_ROS2/src',
        help='FAST_LIO_ROS2/src 目录路径',
    )
    parser.add_argument('--dry-run', action='store_true', help='仅校验锚点，不写入文件')
    args = parser.parse_args()
    apply_patch(Path(args.src_dir).expanduser(), dry_run=args.dry_run)
    return 0


if __name__ == '__main__':
    sys.exit(main())
