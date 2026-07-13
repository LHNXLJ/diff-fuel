// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <plan_env/sdf_map.h>
#include <plan_env/raycast.h>

#include <thread>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/Marker.h>

#include <algorithm>
#include <cmath>

namespace fast_planner {
// SECTION interfaces for setup and query

FastPlannerManager::FastPlannerManager() {
}

FastPlannerManager::~FastPlannerManager() {
  std::cout << "des manager" << std::endl;
}

void FastPlannerManager::initPlanModules(ros::NodeHandle& nh) {
  /* read algorithm parameters */

  nh.param("manager/max_vel", pp_.max_vel_, -1.0);
  nh.param("manager/max_acc", pp_.max_acc_, -1.0);
  nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
  nh.param("manager/accept_vel", pp_.accept_vel_, pp_.max_vel_ + 0.5);
  nh.param("manager/accept_acc", pp_.accept_acc_, pp_.max_acc_ + 0.5);
  nh.param("manager/max_yawdot", pp_.max_yawdot_, -1.0);
  nh.param("manager/dynamic_environment", pp_.dynamic_, -1);
  nh.param("manager/clearance_threshold", pp_.clearance_, -1.0);
  nh.param("manager/local_segment_length", pp_.local_traj_len_, -1.0);
  nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);
  nh.param("manager/bspline_degree", pp_.bspline_degree_, 3);
  nh.param("manager/min_time", pp_.min_time_, false);
  nh.param("manager/polyTraj_piece_length", pp_.polyTraj_piece_length_, 1.5);
  nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
  nh.param("manager/planning_horizon", pp_.planning_horizon_, 5.0);
  nh.param("manager/use_multitopology_trajs", pp_.use_multitopology_trajs_, false);
  nh.param("manager/drone_id", pp_.drone_id_, -1);
  nh.param("manager/show_minco_planned_history", show_minco_planned_history_, false);

  bool use_geometric_path, use_kinodynamic_path, use_topo_path, use_optimization,
      use_active_perception;
  nh.param("manager/use_geometric_path", use_geometric_path, false);
  nh.param("manager/use_kinodynamic_path", use_kinodynamic_path, false);
  nh.param("manager/use_topo_path", use_topo_path, false);
  nh.param("manager/use_optimization", use_optimization, false);
  nh.param("manager/use_active_perception", use_active_perception, false);

  local_data_.traj_id_ = 0;
  sdf_map_.reset(new SDFMap);
  sdf_map_->initMap(nh);
  edt_environment_.reset(new EDTEnvironment);
  edt_environment_->setMap(sdf_map_);

  grid_map_.reset(new GridMap);
  grid_map_->setMap(sdf_map_);

  poly_traj_optimizer_.reset(new ego_planner::PolyTrajOptimizer);
  poly_traj_optimizer_->setParam(nh);
  poly_traj_optimizer_->setEnvironment(grid_map_);

  empty_swarm_traj_.clear();
  poly_traj_optimizer_->setSwarmTrajs(&empty_swarm_traj_);
  poly_traj_optimizer_->setDroneId(pp_.drone_id_);
  poly_traj_optimizer_->setUseMultitopologyTrajs(pp_.use_multitopology_trajs_);
  minco_debug_pub_ =
      nh.advertise<visualization_msgs::Marker>("/planning_vis/minco_debug", 20);

  minco_data_.valid_ = false;
  minco_data_.traj_id_ = 0;

  ROS_INFO("[FUEL_MINCO] PolyTrajOptimizer initialized.");
  ROS_INFO("[FUEL_MINCO] MINCO debug visualization topic: /planning_vis/minco_debug");

  if (use_geometric_path) {
    path_finder_.reset(new Astar);
    // path_finder_->setParam(nh);
    // path_finder_->setEnvironment(edt_environment_);
    // path_finder_->init();
    path_finder_->init(nh, edt_environment_);
  }

  if (use_kinodynamic_path) {
    kino_path_finder_.reset(new KinodynamicAstar);
    kino_path_finder_->setParam(nh);
    kino_path_finder_->setEnvironment(edt_environment_);
    kino_path_finder_->init();
  }

  if (use_optimization) {
    bspline_optimizers_.resize(10);
    for (int i = 0; i < 10; ++i) {
      bspline_optimizers_[i].reset(new BsplineOptimizer);
      bspline_optimizers_[i]->setParam(nh);
      bspline_optimizers_[i]->setEnvironment(edt_environment_);
    }
  }

  if (use_topo_path) {
    topo_prm_.reset(new TopologyPRM);
    topo_prm_->setEnvironment(edt_environment_);
    topo_prm_->init(nh);
  }

  if (use_active_perception) {
    frontier_finder_.reset(new FrontierFinder(edt_environment_, nh));
    heading_planner_.reset(new HeadingPlanner(nh));
    heading_planner_->setMap(sdf_map_);
    visib_util_.reset(new VisibilityUtil(nh));
    visib_util_->setEDTEnvironment(edt_environment_);
    plan_data_.view_cons_.idx_ = -1;
  }
}

void FastPlannerManager::setGlobalWaypoints(vector<Eigen::Vector3d>& waypoints) {
  plan_data_.global_waypoints_ = waypoints;
}

double FastPlannerManager::calcPathLength(const std::vector<Eigen::Vector3d>& path) const {
  if (path.size() < 2) return 0.0;

  double path_len = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    path_len += (path[i] - path[i - 1]).norm();
  }
  return path_len;
}

bool FastPlannerManager::sampleInnerPtsFromPathPoints(
    const std::vector<Eigen::Vector3d>& path, const int piece_nums, Eigen::MatrixXd& innerPs) const {
  innerPs.resize(3, 0);

  const double path_len = calcPathLength(path);
  const int inner_num = piece_nums - 1;
  const double segment_len = piece_nums > 0 ? path_len / static_cast<double>(piece_nums) : 0.0;

  auto logFailure = [&](const int got) {
    ROS_ERROR("[FUEL_MINCO] Failed to sample inner points: need=%d, got=%d, path_size=%zu, "
              "path_len=%.6f, piece_nums=%d, segment_len=%.6f",
              std::max(inner_num, 0), got, path.size(), path_len, piece_nums, segment_len);
  };

  if (path.size() < 2) {
    logFailure(0);
    return false;
  }
  if (piece_nums < 2) {
    logFailure(0);
    return false;
  }
  if (path_len <= 1e-6) {
    logFailure(0);
    return false;
  }

  std::vector<Eigen::Vector3d> sampled;
  sampled.reserve(inner_num);

  double accum_len = 0.0;
  int next_k = 1;

  auto alreadySampled = [&](const Eigen::Vector3d& pt) {
    for (const auto& sampled_pt : sampled) {
      if ((sampled_pt - pt).norm() < 1e-9) return true;
    }
    return false;
  };

  for (size_t i = 1; i < path.size() && next_k <= inner_num; ++i) {
    accum_len += (path[i] - path[i - 1]).norm();

    if (accum_len + 1e-9 >= static_cast<double>(next_k) * segment_len) {
      Eigen::Vector3d candidate;
      if (i < path.size() - 1) {
        candidate = path[i];
      } else {
        if (path.size() < 3) {
          logFailure(static_cast<int>(sampled.size()));
          innerPs.resize(3, 0);
          return false;
        }
        candidate = path[path.size() - 2];
        ROS_WARN("[FUEL_MINCO] Threshold reached at terminal segment, fallback to last internal "
                 "point.");
      }

      if (alreadySampled(candidate)) {
        logFailure(static_cast<int>(sampled.size()));
        innerPs.resize(3, 0);
        return false;
      }
      sampled.push_back(candidate);
      ++next_k;
    }
  }

  if (static_cast<int>(sampled.size()) != inner_num) {
    logFailure(static_cast<int>(sampled.size()));
    innerPs.resize(3, 0);
    return false;
  }

  innerPs.resize(3, inner_num);
  for (int i = 0; i < inner_num; ++i) {
    innerPs.col(i) = sampled[i];
  }

  ROS_INFO("[FUEL_MINCO] Sampled %d inner points from %zu path points, path_len=%.6f, "
           "piece_nums=%d, segment_len=%.6f",
           inner_num, path.size(), path_len, piece_nums, segment_len);
  return true;
}

bool FastPlannerManager::sampleInnerPtsByArcLengthInterpolation(
    const std::vector<Eigen::Vector3d>& path, const int piece_nums, Eigen::MatrixXd& innerPs) const {
  innerPs.resize(3, 0);

  const double path_len = calcPathLength(path);
  const int inner_num = piece_nums - 1;

  auto logFailure = [&]() {
    ROS_ERROR("[FUEL_MINCO] Failed to interpolate inner points: need=%d, path_size=%zu, "
              "path_len=%.6f, piece_nums=%d",
              std::max(inner_num, 0), path.size(), path_len, piece_nums);
  };

  if (path.size() < 2) {
    logFailure();
    return false;
  }
  if (piece_nums < 2) {
    logFailure();
    return false;
  }
  if (path_len <= 1e-6) {
    logFailure();
    return false;
  }

  innerPs.resize(3, inner_num);

  for (int k = 1; k <= inner_num; ++k) {
    const double target_s = path_len * static_cast<double>(k) / static_cast<double>(piece_nums);
    double accum_len = 0.0;
    bool found = false;

    for (size_t i = 1; i < path.size(); ++i) {
      const Eigen::Vector3d segment = path[i] - path[i - 1];
      const double segment_len = segment.norm();
      if (segment_len <= 1e-6) {
        continue;
      }

      const double next_accum_len = accum_len + segment_len;
      if (target_s <= next_accum_len + 1e-9) {
        double ratio = (target_s - accum_len) / segment_len;
        ratio = std::max(0.0, std::min(1.0, ratio));
        const Eigen::Vector3d inner_point = path[i - 1] + ratio * segment;
        if (!inner_point.allFinite()) {
          logFailure();
          innerPs.resize(3, 0);
          return false;
        }

        innerPs.col(k - 1) = inner_point;
        found = true;
        break;
      }

      accum_len = next_accum_len;
    }

    if (!found) {
      logFailure();
      innerPs.resize(3, 0);
      return false;
    }
  }

  ROS_INFO("[FUEL_MINCO] Interpolated %d inner points from %zu path points, path_len=%.3f, "
           "piece_nums=%d",
           inner_num, path.size(), path_len, piece_nums);
  return true;
}

void FastPlannerManager::publishMincoDebugVisualization(
    const std::vector<Eigen::Vector3d>& truncated_path, const Eigen::MatrixXd& innerPs,
    const poly_traj::Trajectory& traj, const bool optimized) {
  auto fillBasicMarker = [](visualization_msgs::Marker& marker, const std::string& ns, const int id,
                            const int type, const Eigen::Vector3d& scale,
                            const Eigen::Vector4d& color) {
    marker.header.frame_id = "world";
    marker.header.stamp = ros::Time::now();
    marker.ns = ns;
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.lifetime = ros::Duration(0.0);
    marker.scale.x = scale.x();
    marker.scale.y = scale.y();
    marker.scale.z = scale.z();
    marker.color.r = color.x();
    marker.color.g = color.y();
    marker.color.b = color.z();
    marker.color.a = color.w();
  };

  auto toPoint = [](const Eigen::Vector3d& point, const double z_offset) {
    geometry_msgs::Point ros_point;
    ros_point.x = point.x();
    ros_point.y = point.y();
    ros_point.z = point.z() + z_offset;
    return ros_point;
  };

  visualization_msgs::Marker raw_path_marker;
  fillBasicMarker(raw_path_marker, "minco_truncated_path", 0, visualization_msgs::Marker::LINE_STRIP,
                  Eigen::Vector3d(0.025, 0.025, 0.025), Eigen::Vector4d(0.55, 0.70, 0.90, 0.45));
  if (truncated_path.size() >= 2) {
    for (const auto& point : truncated_path) {
      if (point.allFinite()) raw_path_marker.points.push_back(toPoint(point, 0.03));
    }
    minco_debug_pub_.publish(raw_path_marker);
  }

  visualization_msgs::Marker inner_points_marker;
  fillBasicMarker(inner_points_marker, "minco_inner_points", 1,
                  visualization_msgs::Marker::SPHERE_LIST, Eigen::Vector3d(0.18, 0.18, 0.18),
                  Eigen::Vector4d(1.0, 1.0, 0.0, 1.0));
  if (innerPs.cols() > 0) {
    for (int i = 0; i < innerPs.cols(); ++i) {
      const Eigen::Vector3d point = innerPs.col(i);
      if (point.allFinite()) inner_points_marker.points.push_back(toPoint(point, 0.06));
    }
    minco_debug_pub_.publish(inner_points_marker);
  }

  const double duration = traj.getTotalDuration();
  if (duration <= 1e-6) {
    ROS_WARN("[FUEL_MINCO] Skip MINCO traj visualization because duration is invalid.");
  } else {
    visualization_msgs::Marker traj_marker;
    const std::string ns = optimized ? "minco_traj_optimized" : "minco_traj_fallback";
    const Eigen::Vector4d color =
        optimized ? Eigen::Vector4d(0.0, 1.0, 0.0, 1.0) : Eigen::Vector4d(1.0, 0.35, 0.0, 1.0);
    fillBasicMarker(traj_marker, ns, 2, visualization_msgs::Marker::LINE_STRIP,
                    Eigen::Vector3d(0.08, 0.08, 0.08), color);

    const double dt = 0.05;
    for (double t = 0.0; t <= duration; t += dt) {
      const Eigen::Vector3d point = traj.getPos(t);
      if (point.allFinite()) traj_marker.points.push_back(toPoint(point, 0.09));
    }
    const Eigen::Vector3d end_point = traj.getPos(duration);
    if (end_point.allFinite()) traj_marker.points.push_back(toPoint(end_point, 0.09));
    minco_debug_pub_.publish(traj_marker);

    const double history_dt = 0.08;
    for (double t = 0.0; t <= duration; t += history_dt) {
      const Eigen::Vector3d point = traj.getPos(t);
      if (!point.allFinite()) continue;
      if (!minco_traj_history_points_.empty() &&
          (point - minco_traj_history_points_.back()).norm() < 1e-3) {
        continue;
      }
      minco_traj_history_points_.push_back(point);
    }
    if (end_point.allFinite()) {
      if (minco_traj_history_points_.empty() ||
          (end_point - minco_traj_history_points_.back()).norm() >= 1e-3) {
        minco_traj_history_points_.push_back(end_point);
      }
    }
    while (minco_traj_history_points_.size() > minco_traj_history_max_points_) {
      minco_traj_history_points_.erase(minco_traj_history_points_.begin());
    }
  }

  if (minco_traj_history_points_.size() >= 2 && show_minco_planned_history_) {
    // Planned history, not executed trajectory. Use /planning/travel_traj for executed trace.
    visualization_msgs::Marker history_marker;
    fillBasicMarker(history_marker, "minco_planned_history", 10,
                    visualization_msgs::Marker::LINE_STRIP, Eigen::Vector3d(0.025, 0.025, 0.025),
                    Eigen::Vector4d(0.45, 0.45, 0.65, 0.35));
    for (const auto& point : minco_traj_history_points_) {
      if (point.allFinite()) history_marker.points.push_back(toPoint(point, 0.15));
    }
    minco_debug_pub_.publish(history_marker);
  }

  visualization_msgs::Marker start_goal_marker;
  fillBasicMarker(start_goal_marker, "minco_start_goal", 3,
                  visualization_msgs::Marker::SPHERE_LIST, Eigen::Vector3d(0.22, 0.22, 0.22),
                  Eigen::Vector4d(1.0, 0.0, 1.0, 1.0));
  if (truncated_path.size() >= 2) {
    if (truncated_path.front().allFinite()) {
      start_goal_marker.points.push_back(toPoint(truncated_path.front(), 0.12));
    }
    if (truncated_path.back().allFinite()) {
      start_goal_marker.points.push_back(toPoint(truncated_path.back(), 0.12));
    }
    minco_debug_pub_.publish(start_goal_marker);
  }

  ROS_INFO_THROTTLE(1.0,
                    "[FUEL_MINCO] Published MINCO debug visualization: optimized=%s, raw_pts=%zu, "
                    "inner_pts=%d, traj_duration=%.3f, history_pts=%zu",
                    optimized ? "true" : "false", truncated_path.size(),
                    static_cast<int>(innerPs.cols()), duration,
                    minco_traj_history_points_.size());
}

bool FastPlannerManager::planExploreTrajMinco(
    const std::vector<Eigen::Vector3d>& truncated_path, const Eigen::Vector3d& start_vel,
    const Eigen::Vector3d& start_acc, const double& time_lb) {
  if (!poly_traj_optimizer_) {
    ROS_ERROR("[FUEL_MINCO] PolyTrajOptimizer is not initialized.");
    minco_data_.valid_ = false;
    return false;
  }

  if (truncated_path.size() < 2) {
    ROS_ERROR("[FUEL_MINCO] truncated_path too short: path_size=%zu", truncated_path.size());
    minco_data_.valid_ = false;
    return false;
  }

  const Eigen::Vector3d start_pos = truncated_path.front();
  const Eigen::Vector3d target_pos = truncated_path.back();

  if (!minco_traj_history_points_.empty() &&
      (start_pos - minco_traj_history_points_.back()).norm() > 3.0) {
    ROS_WARN("[FUEL_MINCO] Clear MINCO traj history due to large jump: dist=%.3f",
             (start_pos - minco_traj_history_points_.back()).norm());
    minco_traj_history_points_.clear();
  }

  const double path_len = calcPathLength(truncated_path);
  if (path_len <= 1e-6) {
    ROS_ERROR("[FUEL_MINCO] Invalid path length: path_size=%zu, path_len=%.6f",
              truncated_path.size(), path_len);
    minco_data_.valid_ = false;
    return false;
  }

  if (pp_.polyTraj_piece_length_ <= 1e-6) {
    ROS_ERROR("[FUEL_MINCO] Invalid polyTraj_piece_length: %.6f",
              pp_.polyTraj_piece_length_);
    minco_data_.valid_ = false;
    return false;
  }

  int piece_nums = static_cast<int>(std::ceil(path_len / pp_.polyTraj_piece_length_));
  const int min_piece_nums = 3;
  piece_nums = std::max(piece_nums, min_piece_nums);

  Eigen::MatrixXd innerPs;
  ROS_INFO("[FUEL_MINCO] use arc-length interpolation sampling, path_size=%zu, path_len=%.3f, "
           "piece_nums=%d",
           truncated_path.size(), path_len, piece_nums);
  if (!sampleInnerPtsByArcLengthInterpolation(truncated_path, piece_nums, innerPs)) {
    ROS_ERROR("[FUEL_MINCO] Failed to interpolate inner points.");
    minco_data_.valid_ = false;
    return false;
  }

  Eigen::Matrix3d headState, tailState;

  Eigen::Vector3d tail_vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d tail_acc = Eigen::Vector3d::Zero();

  double tail_speed = 0.35;
  if (pp_.max_vel_ > 1e-3) {
    tail_speed = std::min(0.35, 0.25 * pp_.max_vel_);
  }

  if (truncated_path.size() >= 2) {
    Eigen::Vector3d tail_dir =
        truncated_path.back() - truncated_path[truncated_path.size() - 2];

    if (tail_dir.norm() > 1e-3) {
      tail_dir.normalize();
      tail_vel = tail_speed * tail_dir;
    }
  }

  if (tail_vel.norm() < 1e-6) {
    Eigen::Vector3d whole_dir = target_pos - start_pos;
    if (whole_dir.norm() > 1e-3) {
      whole_dir.normalize();
      tail_vel = tail_speed * whole_dir;
      ROS_WARN("[FUEL_MINCO] tail_vel fallback to whole-path direction, path_size=%zu",
               truncated_path.size());
    }
  }

  headState << start_pos, start_vel, start_acc;
  tailState << target_pos, tail_vel, tail_acc;

  ROS_WARN("[FUEL_MINCO] boundary states: start_vel_norm=%.3f, tail_vel_norm=%.3f, tail_vel=(%.3f, %.3f, %.3f)",
           start_vel.norm(),
           tail_vel.norm(),
           tail_vel.x(),
           tail_vel.y(),
           tail_vel.z());

  const double min_piece_time = 0.7;
  const double default_nominal_vel = 0.6;

  double nominal_vel = default_nominal_vel;
  if (pp_.max_vel_ > 1e-3) {
    nominal_vel = std::min(default_nominal_vel, 0.5 * pp_.max_vel_);
  }
  nominal_vel = std::max(0.3, nominal_vel);

  double total_time = path_len / nominal_vel;
  total_time = std::max(total_time, time_lb + 0.8);
  total_time = std::max(total_time, static_cast<double>(piece_nums) * min_piece_time);

  Eigen::VectorXd piece_dur_vec =
      Eigen::VectorXd::Constant(piece_nums, total_time / static_cast<double>(piece_nums));
  ROS_INFO("[FUEL_MINCO] time allocation: path_len=%.3f, nominal_vel=%.3f, piece_nums=%d, "
           "total_time=%.3f, piece_dt=%.3f",
           path_len, nominal_vel, piece_nums, total_time, total_time / piece_nums);

  double final_cost = 0.0;
  poly_traj::Trajectory result_traj;
  bool optimized = false;
  bool success = false;

  poly_traj_optimizer_->setIfTouchGoal(true);

  poly_traj::MinJerkOpt init_mjo;
  init_mjo.reset(headState, tailState, piece_nums);
  init_mjo.generate(innerPs, piece_dur_vec);

  std::vector<std::pair<int, int>> init_segments;
  const auto init_check_ret =
      poly_traj_optimizer_->finelyCheckAndSetConstraintPoints(init_segments, init_mjo, true);

  ROS_WARN("[FUEL_MINCO] init finelyCheckAndSetConstraintPoints ret=%d, segments=%zu",
           static_cast<int>(init_check_ret), init_segments.size());

  ROS_WARN("[FUEL_MINCO] Ready to call PolyTrajOptimizer: init_check_ret=%d, segments=%zu, "
           "piece_nums=%d, inner_pts=%d",
           static_cast<int>(init_check_ret), init_segments.size(), piece_nums,
           static_cast<int>(innerPs.cols()));

  if (init_check_ret != ego_planner::PolyTrajOptimizer::CHK_RET::ERR) {
    success = poly_traj_optimizer_->optimizeTrajectory(
        headState, tailState, innerPs, piece_dur_vec, final_cost);
  } else {
    ROS_WARN("[FUEL_MINCO] Skip PolyTrajOptimizer because init finelyCheck returned ERR.");
  }

  if (success) {
    ROS_INFO("[FUEL_MINCO] PolyTrajOptimizer succeeded.");
    result_traj = poly_traj_optimizer_->getMinJerkOpt().getTraj();
    optimized = true;
  } else {
    ROS_WARN("[FUEL_MINCO] PolyTrajOptimizer failed or skipped, fallback to raw MinJerkOpt.");
    final_cost = 0.0;
    poly_traj::MinJerkOpt fallback_mjo;
    fallback_mjo.reset(headState, tailState, piece_nums);
    fallback_mjo.generate(innerPs, piece_dur_vec);
    result_traj = fallback_mjo.getTraj();
  }

  const double result_duration = result_traj.getTotalDuration();
  if (result_duration <= 1e-6) {
    minco_data_.valid_ = false;
    ROS_ERROR("[FUEL_MINCO] Fallback MinJerkOpt generated invalid trajectory.");
    return false;
  }

  minco_data_.traj_ = result_traj;
  minco_data_.duration_ = minco_data_.traj_.getTotalDuration();
  minco_data_.start_time_ = ros::Time::now();
  minco_data_.start_pos_ = start_pos;
  minco_data_.traj_id_ += 1;
  minco_data_.valid_ = true;
  publishMincoDebugVisualization(truncated_path, innerPs, minco_data_.traj_, optimized);

  ROS_INFO("[FUEL_MINCO] MINCO trajectory generated: optimized=%s, path_size=%zu, "
           "path_len=%.3f, piece_nums=%d, inner_pts=%d, total_time=%.3f, duration=%.3f, "
           "cost=%.3f",
           optimized ? "true" : "false", truncated_path.size(), path_len, piece_nums,
           static_cast<int>(innerPs.cols()), total_time, minco_data_.duration_, final_cost);

  return true;
}

bool FastPlannerManager::checkTrajCollision(double& distance) {
  double t_now = (ros::Time::now() - local_data_.start_time_).toSec();

  Eigen::Vector3d cur_pt = local_data_.position_traj_.evaluateDeBoorT(t_now);
  double radius = 0.0;
  Eigen::Vector3d fut_pt;
  double fut_t = 0.02;

  while (radius < 6.0 && t_now + fut_t < local_data_.duration_) {
    fut_pt = local_data_.position_traj_.evaluateDeBoorT(t_now + fut_t);
    // double dist = edt_environment_->sdf_map_->getDistance(fut_pt);
    if (sdf_map_->getInflateOccupancy(fut_pt) == 1) {
      distance = radius;
      // std::cout << "collision at: " << fut_pt.transpose() << ", dist: " << dist << std::endl;
      std::cout << "collision at: " << fut_pt.transpose() << std::endl;
      return false;
    }
    radius = (fut_pt - cur_pt).norm();
    fut_t += 0.02;
  }

  return true;
}

// !SECTION

// SECTION kinodynamic replanning

bool FastPlannerManager::kinodynamicReplan(const Eigen::Vector3d& start_pt,
    const Eigen::Vector3d& start_vel, const Eigen::Vector3d& start_acc,
    const Eigen::Vector3d& end_pt, const Eigen::Vector3d& end_vel, const double& time_lb) {
  std::cout << "[Kino replan]: start: " << start_pt.transpose() << ", " << start_vel.transpose()
            << ", " << start_acc.transpose() << ", goal:" << end_pt.transpose() << ", "
            << end_vel.transpose() << endl;

  if ((start_pt - end_pt).norm() < 1e-2) {
    cout << "Close goal" << endl;
    return false;
  }

  Eigen::Vector3d init_pos = start_pt;
  Eigen::Vector3d init_vel = start_vel;
  Eigen::Vector3d init_acc = start_acc;

  // Kinodynamic path searching

  auto t1 = ros::Time::now();

  kino_path_finder_->reset();
  int status = kino_path_finder_->search(start_pt, start_vel, start_acc, end_pt, end_vel, true);
  if (status == KinodynamicAstar::NO_PATH) {
    ROS_ERROR("search 1 fail");
    // Retry
    kino_path_finder_->reset();
    status = kino_path_finder_->search(start_pt, start_vel, start_acc, end_pt, end_vel, false);
    if (status == KinodynamicAstar::NO_PATH) {
      cout << "[Kino replan]: Can't find path." << endl;
      return false;
    }
  }
  plan_data_.kino_path_ = kino_path_finder_->getKinoTraj(0.01);

  double t_search = (ros::Time::now() - t1).toSec();
  t1 = ros::Time::now();

  // Parameterize path to B-spline
  double ts = pp_.ctrl_pt_dist / pp_.max_vel_;
  vector<Eigen::Vector3d> point_set, start_end_derivatives;
  kino_path_finder_->getSamples(ts, point_set, start_end_derivatives);

  // std::cout << "point set:" << std::endl;
  // for (auto pt : point_set) std::cout << pt.transpose() << std::endl;
  // std::cout << "derivative:" << std::endl;
  // for (auto dr : start_end_derivatives) std::cout << dr.transpose() << std::endl;

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(
      ts, point_set, start_end_derivatives, pp_.bspline_degree_, ctrl_pts);
  NonUniformBspline init(ctrl_pts, pp_.bspline_degree_, ts);

  // B-spline-based optimization
  int cost_function = BsplineOptimizer::NORMAL_PHASE;
  if (pp_.min_time_) cost_function |= BsplineOptimizer::MINTIME;
  vector<Eigen::Vector3d> start, end;
  init.getBoundaryStates(2, 0, start, end);
  bspline_optimizers_[0]->setBoundaryStates(start, end);
  if (time_lb > 0) bspline_optimizers_[0]->setTimeLowerBound(time_lb);

  bspline_optimizers_[0]->optimize(ctrl_pts, ts, cost_function, 1, 1);
  local_data_.position_traj_.setUniformBspline(ctrl_pts, pp_.bspline_degree_, ts);

  vector<Eigen::Vector3d> start2, end2;
  local_data_.position_traj_.getBoundaryStates(2, 0, start2, end2);
  std::cout << "State error: (" << (start2[0] - start[0]).norm() << ", "
            << (start2[1] - start[1]).norm() << ", " << (start2[2] - start[2]).norm() << ")"
            << std::endl;

  double t_opt = (ros::Time::now() - t1).toSec();
  ROS_WARN("Kino t: %lf, opt: %lf", t_search, t_opt);

  // t1 = ros::Time::now();

  // // Adjust time and refine

  // double dt;
  // for (int i = 0; i < 2; ++i)
  // {
  //   NonUniformBspline pos = NonUniformBspline(ctrl_pts, pp_.bspline_degree_, ts);
  //   pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_);
  //   pos.lengthenTime(min(1.01, pos.checkRatio()));
  //   double duration = pos.getTimeSum();
  //   dt = duration / double(pos.getControlPoint().rows() - pp_.bspline_degree_);

  //   point_set.clear();
  //   for (double time = 0.0; time <= duration + 1e-4; time += dt)
  //     point_set.push_back(pos.evaluateDeBoorT(time));
  //   NonUniformBspline::parameterizeToBspline(dt, point_set, start_end_derivatives,
  //   pp_.bspline_degree_, ctrl_pts);
  //   bspline_optimizers_[0]->optimize(ctrl_pts, dt, cost_function, 1, 1);
  // }
  // local_data_.position_traj_.setUniformBspline(ctrl_pts, pp_.bspline_degree_, dt);

  // iterative time adjustment

  // double to = pos.getTimeSum();
  // pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_);
  // bool feasible = pos.checkFeasibility(false);

  // int iter_num = 0;
  // while (!feasible && ros::ok()) {

  //   feasible = pos.reallocateTime();

  //   if (++iter_num >= 3) break;
  // }

  // // pos.checkFeasibility(true);
  // // cout << "[Main]: iter num: " << iter_num << endl;

  // double tn = pos.getTimeSum();

  // cout << "[kino replan]: Reallocate ratio: " << tn / to << endl;
  // if (tn / to > 3.0) ROS_ERROR("reallocate error.");

  // t_adjust = (ros::Time::now() - t1).toSec();

  // // save planned results

  // local_data_.position_traj_ = pos;

  // double t_total = t_search + t_opt + t_adjust;
  // cout << "[kino replan]: time: " << t_total << ", search: " << t_search << ",
  // optimize: " << t_opt
  //      << ", adjust time:" << t_adjust << endl;

  // pp_.time_search_   = t_search;
  // pp_.time_optimize_ = t_opt;
  // pp_.time_adjust_   = t_adjust;

  // int rd = rand() % 2;
  // if (rd == 0) {
  //   updateTrajInfo();
  //   return true;
  // } else
  //   return false;

  updateTrajInfo();
  return true;
}

void FastPlannerManager::planExploreTraj(const vector<Eigen::Vector3d>& tour,
    const Eigen::Vector3d& cur_vel, const Eigen::Vector3d& cur_acc, const double& time_lb) {
  if (tour.empty()) ROS_ERROR("Empty path to traj planner");

  // Generate traj through waypoints-based method
  const int pt_num = tour.size();
  Eigen::MatrixXd pos(pt_num, 3);
  for (int i = 0; i < pt_num; ++i) pos.row(i) = tour[i];

  Eigen::Vector3d zero(0, 0, 0);
  Eigen::VectorXd times(pt_num - 1);
  for (int i = 0; i < pt_num - 1; ++i)
    times(i) = (pos.row(i + 1) - pos.row(i)).norm() / (pp_.max_vel_ * 0.5);

  PolynomialTraj init_traj;
  PolynomialTraj::waypointsTraj(pos, cur_vel, zero, cur_acc, zero, times, init_traj);

  // B-spline-based optimization
  vector<Vector3d> points, boundary_deri;
  double duration = init_traj.getTotalTime();
  int seg_num = init_traj.getLength() / pp_.ctrl_pt_dist;
  seg_num = max(8, seg_num);
  double dt = duration / double(seg_num);

  std::cout << "duration: " << duration << ", seg_num: " << seg_num << ", dt: " << dt << std::endl;

  for (double ts = 0.0; ts <= duration + 1e-4; ts += dt)
    points.push_back(init_traj.evaluate(ts, 0));
  boundary_deri.push_back(init_traj.evaluate(0.0, 1));
  boundary_deri.push_back(init_traj.evaluate(duration, 1));
  boundary_deri.push_back(init_traj.evaluate(0.0, 2));
  boundary_deri.push_back(init_traj.evaluate(duration, 2));

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(
      dt, points, boundary_deri, pp_.bspline_degree_, ctrl_pts);
  NonUniformBspline tmp_traj(ctrl_pts, pp_.bspline_degree_, dt);

  int cost_func = BsplineOptimizer::NORMAL_PHASE;
  if (pp_.min_time_) cost_func |= BsplineOptimizer::MINTIME;

  vector<Vector3d> start, end;
  tmp_traj.getBoundaryStates(2, 0, start, end);
  bspline_optimizers_[0]->setBoundaryStates(start, end);
  if (time_lb > 0) bspline_optimizers_[0]->setTimeLowerBound(time_lb);

  bspline_optimizers_[0]->optimize(ctrl_pts, dt, cost_func, 1, 1);
  local_data_.position_traj_.setUniformBspline(ctrl_pts, pp_.bspline_degree_, dt);

  updateTrajInfo();
}

// !SECTION

// SECTION topological replanning

bool FastPlannerManager::planGlobalTraj(const Eigen::Vector3d& start_pos) {
  plan_data_.clearTopoPaths();

  // Generate global reference trajectory
  vector<Eigen::Vector3d> points = plan_data_.global_waypoints_;
  if (points.size() == 0) std::cout << "no global waypoints!" << std::endl;

  points.insert(points.begin(), start_pos);

  // Insert intermediate points if two waypoints are too far
  vector<Eigen::Vector3d> inter_points;
  const double dist_thresh = 4.0;

  for (int i = 0; i < points.size() - 1; ++i) {
    inter_points.push_back(points.at(i));
    double dist = (points.at(i + 1) - points.at(i)).norm();
    if (dist > dist_thresh) {
      int id_num = floor(dist / dist_thresh) + 1;
      for (int j = 1; j < id_num; ++j) {
        Eigen::Vector3d inter_pt =
            points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
        inter_points.push_back(inter_pt);
      }
    }
  }
  inter_points.push_back(points.back());

  // At least 3 waypoints are required to solve the problem
  if (inter_points.size() == 2) {
    Eigen::Vector3d mid = (inter_points[0] + inter_points[1]) * 0.5;
    inter_points.insert(inter_points.begin() + 1, mid);
  }

  int pt_num = inter_points.size();
  Eigen::MatrixXd pos(pt_num, 3);
  for (int i = 0; i < pt_num; ++i) pos.row(i) = inter_points[i];

  Eigen::Vector3d zero(0, 0, 0);
  Eigen::VectorXd time(pt_num - 1);
  for (int i = 0; i < pt_num - 1; ++i)
    time(i) = (pos.row(i + 1) - pos.row(i)).norm() / (pp_.max_vel_ * 0.5);

  time(0) += pp_.max_vel_ / (2 * pp_.max_acc_);
  time(time.rows() - 1) += pp_.max_vel_ / (2 * pp_.max_acc_);

  PolynomialTraj gl_traj;
  PolynomialTraj::waypointsTraj(pos, zero, zero, zero, zero, time, gl_traj);

  auto time_now = ros::Time::now();
  global_data_.setGlobalTraj(gl_traj, time_now);

  // truncate a local trajectory

  double dt, duration;
  Eigen::MatrixXd ctrl_pts = paramLocalTraj(0.0, dt, duration);
  NonUniformBspline bspline(ctrl_pts, pp_.bspline_degree_, dt);

  std::cout << "ctrl pt: " << ctrl_pts.rows() << std::endl;

  global_data_.setLocalTraj(bspline, 0.0, duration, 0.0);
  local_data_.position_traj_ = bspline;
  local_data_.start_time_ = time_now;
  ROS_INFO("global trajectory generated.");

  updateTrajInfo();

  return true;
}

bool FastPlannerManager::topoReplan(bool collide) {
  ros::Time t1, t2;

  /* truncate a new local segment for replanning */
  ros::Time time_now = ros::Time::now();
  double t_now = (time_now - global_data_.global_start_time_).toSec();
  double local_traj_dt, local_traj_duration;

  Eigen::MatrixXd ctrl_pts = paramLocalTraj(t_now, local_traj_dt, local_traj_duration);
  NonUniformBspline init_traj(ctrl_pts, pp_.bspline_degree_, local_traj_dt);
  local_data_.start_time_ = time_now;

  std::cout << "dt: " << local_traj_dt << ", dur: " << local_traj_duration << std::endl;

  if (!collide) {
    // No collision detected, but we can further refine the trajectory
    refineTraj(init_traj);
    double time_change = init_traj.getTimeSum() - local_traj_duration;
    local_data_.position_traj_ = init_traj;
    global_data_.setLocalTraj(
        local_data_.position_traj_, t_now, local_traj_duration + time_change + t_now, time_change);
    // local_data_.position_traj_ = init_traj;
    // global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + t_now, 0.0);
  } else {
    // Find topologically distinctive path and guide optimization in parallel
    plan_data_.initial_local_segment_ = init_traj;
    vector<Eigen::Vector3d> colli_start, colli_end, start_pts, end_pts;
    findCollisionRange(colli_start, colli_end, start_pts, end_pts);

    if (colli_start.size() == 1 && colli_end.size() == 0) {
      ROS_WARN("Init traj ends in obstacle, no replanning.");
      local_data_.position_traj_ = init_traj;
      global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + t_now, 0.0);
    } else {
      // Call topological replanning when local segment is in collision
      /* Search topological distinctive paths */
      ROS_INFO("[Topo]: ---------");
      plan_data_.clearTopoPaths();
      list<GraphNode::Ptr> graph;
      vector<vector<Eigen::Vector3d>> raw_paths, filtered_paths, select_paths;
      topo_prm_->findTopoPaths(colli_start.front(), colli_end.back(), start_pts, end_pts, graph,
          raw_paths, filtered_paths, select_paths);

      if (select_paths.size() == 0) {
        ROS_WARN("No path.");
        return false;
      }
      plan_data_.addTopoPaths(graph, raw_paths, filtered_paths, select_paths);

      /* Optimize trajectory using different topo guiding paths */
      ROS_INFO("[Optimize]: ---------");
      t1 = ros::Time::now();

      plan_data_.topo_traj_pos1_.resize(select_paths.size());
      plan_data_.topo_traj_pos2_.resize(select_paths.size());
      vector<thread> optimize_threads;
      for (int i = 0; i < select_paths.size(); ++i) {
        optimize_threads.emplace_back(&FastPlannerManager::optimizeTopoBspline, this, t_now,
            local_traj_duration, select_paths[i], i);
        // optimizeTopoBspline(t_now, local_traj_duration,
        // select_paths[i], origin_len, i);
      }
      for (int i = 0; i < select_paths.size(); ++i) optimize_threads[i].join();

      double t_opt = (ros::Time::now() - t1).toSec();
      cout << "[planner]: optimization time: " << t_opt << endl;

      NonUniformBspline best_traj;
      selectBestTraj(best_traj);
      refineTraj(best_traj);
      double time_change = best_traj.getTimeSum() - local_traj_duration;

      local_data_.position_traj_ = best_traj;
      global_data_.setLocalTraj(local_data_.position_traj_, t_now,
          local_traj_duration + time_change + t_now, time_change);
    }
  }
  updateTrajInfo();

  double tr = (ros::Time::now() - time_now).toSec();
  ROS_WARN("Replan time: %lf", tr);

  return true;
}

void FastPlannerManager::selectBestTraj(NonUniformBspline& traj) {
  // sort by jerk
  vector<NonUniformBspline>& trajs = plan_data_.topo_traj_pos2_;
  sort(trajs.begin(), trajs.end(),
      [](NonUniformBspline& tj1, NonUniformBspline& tj2) { return tj1.getJerk() < tj2.getJerk(); });
  traj = trajs[0];
}

void FastPlannerManager::refineTraj(NonUniformBspline& best_traj) {
  ros::Time t1 = ros::Time::now();
  plan_data_.no_visib_traj_ = best_traj;

  int cost_function = BsplineOptimizer::NORMAL_PHASE;
  if (pp_.min_time_) cost_function |= BsplineOptimizer::MINTIME;

  // ViewConstraint view_cons;
  // visib_util_->calcViewConstraint(best_traj, view_cons);
  // plan_data_.view_cons_ = view_cons;
  // if (view_cons.idx_ >= 0)
  // {
  //   cost_function |= BsplineOptimizer::VIEWCONS;
  //   bspline_optimizers_[0]->setViewConstraint(view_cons);
  // }

  // Refine selected best traj
  Eigen::MatrixXd ctrl_pts = best_traj.getControlPoint();
  double dt = best_traj.getKnotSpan();
  vector<Eigen::Vector3d> start1, end1;
  best_traj.getBoundaryStates(2, 0, start1, end1);

  bspline_optimizers_[0]->setBoundaryStates(start1, end1);
  bspline_optimizers_[0]->optimize(ctrl_pts, dt, cost_function, 2, 2);
  best_traj.setUniformBspline(ctrl_pts, pp_.bspline_degree_, dt);

  vector<Eigen::Vector3d> start2, end2;
  best_traj.getBoundaryStates(2, 2, start2, end2);
  for (int i = 0; i < 3; ++i)
    std::cout << "error start: " << (start1[i] - start2[i]).norm() << std::endl;
  for (int i = 0; i < 1; ++i)
    std::cout << "error end  : " << (end1[i] - end2[i]).norm() << std::endl;
}

void FastPlannerManager::updateTrajInfo() {
  local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
  local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();

  local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
  local_data_.duration_ = local_data_.position_traj_.getTimeSum();

  local_data_.traj_id_ += 1;
}

void FastPlannerManager::reparamBspline(NonUniformBspline& bspline, double ratio,
    Eigen::MatrixXd& ctrl_pts, double& dt, double& time_inc) {
  int prev_num = bspline.getControlPoint().rows();
  double time_origin = bspline.getTimeSum();

  int seg_num = bspline.getControlPoint().rows() - pp_.bspline_degree_;
  ratio = min(1.01, ratio);

  bspline.lengthenTime(ratio);
  double duration = bspline.getTimeSum();
  dt = duration / double(seg_num);
  time_inc = duration - time_origin;

  vector<Eigen::Vector3d> point_set;
  for (double time = 0.0; time <= duration + 1e-4; time += dt)
    point_set.push_back(bspline.evaluateDeBoorT(time));
  NonUniformBspline::parameterizeToBspline(
      dt, point_set, plan_data_.local_start_end_derivative_, pp_.bspline_degree_, ctrl_pts);
  // ROS_WARN("prev: %d, new: %d", prev_num, ctrl_pts.rows());
}

void FastPlannerManager::optimizeTopoBspline(
    double start_t, double duration, vector<Eigen::Vector3d> guide_path, int traj_id) {
  auto t1 = ros::Time::now();

  // Re-parameterize B-spline according to the length of guide path
  int seg_num = topo_prm_->pathLength(guide_path) / pp_.ctrl_pt_dist;
  seg_num = max(6, seg_num);  // Min number required for optimizing
  double dt = duration / double(seg_num);
  Eigen::MatrixXd ctrl_pts = reparamLocalTraj(start_t, duration, dt);

  NonUniformBspline tmp_traj(ctrl_pts, pp_.bspline_degree_, dt);
  vector<Eigen::Vector3d> start, end;
  tmp_traj.getBoundaryStates(2, 0, start, end);

  // std::cout << "ctrl pt num: " << ctrl_pts.rows() << std::endl;

  // Discretize the guide path and align it with B-spline control points
  vector<Eigen::Vector3d> tmp_pts, guide_pts;
  if (pp_.bspline_degree_ == 3 || pp_.bspline_degree_ == 5) {
    topo_prm_->pathToGuidePts(guide_path, int(ctrl_pts.rows()) - 2, tmp_pts);
    guide_pts.insert(guide_pts.end(), tmp_pts.begin() + 2, tmp_pts.end() - 2);
    if (guide_pts.size() != int(ctrl_pts.rows()) - 6) ROS_WARN("Incorrect guide for 3 degree");
  } else if (pp_.bspline_degree_ == 4) {
    topo_prm_->pathToGuidePts(guide_path, int(2 * ctrl_pts.rows()) - 7, tmp_pts);
    for (int i = 0; i < tmp_pts.size(); ++i) {
      if (i % 2 == 1 && i >= 5 && i <= tmp_pts.size() - 6) guide_pts.push_back(tmp_pts[i]);
    }
    if (guide_pts.size() != int(ctrl_pts.rows()) - 8) ROS_WARN("Incorrect guide for 4 degree");
  }

  // std::cout << "guide pt num: " << guide_pt.size() << std::endl;

  double tm1 = (ros::Time::now() - t1).toSec();
  t1 = ros::Time::now();

  // First phase, path-guided optimization
  bspline_optimizers_[traj_id]->setBoundaryStates(start, end);
  bspline_optimizers_[traj_id]->setGuidePath(guide_pts);
  bspline_optimizers_[traj_id]->optimize(ctrl_pts, dt, BsplineOptimizer::GUIDE_PHASE, 0, 1);
  plan_data_.topo_traj_pos1_[traj_id] = NonUniformBspline(ctrl_pts, pp_.bspline_degree_, dt);

  double tm2 = (ros::Time::now() - t1).toSec();
  t1 = ros::Time::now();

  // Second phase, smooth+safety+feasibility
  int cost_func = BsplineOptimizer::NORMAL_PHASE;
  // if (pp_.min_time_)
  //   cost_func |= BsplineOptimizer::MINTIME;
  bspline_optimizers_[traj_id]->setBoundaryStates(start, end);
  bspline_optimizers_[traj_id]->optimize(ctrl_pts, dt, cost_func, 1, 1);
  plan_data_.topo_traj_pos2_[traj_id] = NonUniformBspline(ctrl_pts, pp_.bspline_degree_, dt);

  double tm3 = (ros::Time::now() - t1).toSec();
  // ROS_INFO("optimization %d cost %lf, %lf, %lf seconds.", traj_id, tm1, tm2, tm3);
}

Eigen::MatrixXd FastPlannerManager::paramLocalTraj(double start_t, double& dt, double& duration) {
  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;
  global_data_.getTrajInfoInSphere(start_t, pp_.local_traj_len_, pp_.ctrl_pt_dist, point_set,
      start_end_derivative, dt, duration);

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(
      dt, point_set, start_end_derivative, pp_.bspline_degree_, ctrl_pts);
  plan_data_.local_start_end_derivative_ = start_end_derivative;

  return ctrl_pts;
}

Eigen::MatrixXd FastPlannerManager::reparamLocalTraj(
    const double& start_t, const double& duration, const double& dt) {
  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajInfoInDuration(start_t, duration, dt, point_set, start_end_derivative);
  plan_data_.local_start_end_derivative_ = start_end_derivative;

  /* parameterization of B-spline */
  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(
      dt, point_set, start_end_derivative, pp_.bspline_degree_, ctrl_pts);
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

void FastPlannerManager::findCollisionRange(vector<Eigen::Vector3d>& colli_start,
    vector<Eigen::Vector3d>& colli_end, vector<Eigen::Vector3d>& start_pts,
    vector<Eigen::Vector3d>& end_pts) {
  bool last_safe = true, safe;
  double t_m, t_mp;
  NonUniformBspline* initial_traj = &plan_data_.initial_local_segment_;
  initial_traj->getTimeSpan(t_m, t_mp);

  /* find range of collision */
  double t_s = -1.0, t_e;
  for (double tc = t_m; tc <= t_mp + 1e-4; tc += 0.05) {
    Eigen::Vector3d ptc = initial_traj->evaluateDeBoor(tc);
    safe = edt_environment_->evaluateCoarseEDT(ptc, -1.0) < topo_prm_->clearance_ ? false : true;

    if (last_safe && !safe) {
      colli_start.push_back(initial_traj->evaluateDeBoor(tc - 0.05));
      if (t_s < 0.0) t_s = tc - 0.05;
    } else if (!last_safe && safe) {
      colli_end.push_back(ptc);
      t_e = tc;
    }

    last_safe = safe;
  }

  if (colli_start.size() == 0) return;

  if (colli_start.size() == 1 && colli_end.size() == 0) return;

  /* find start and end safe segment */
  double dt = initial_traj->getKnotSpan();
  int sn = ceil((t_s - t_m) / dt);
  dt = (t_s - t_m) / sn;

  for (double tc = t_m; tc <= t_s + 1e-4; tc += dt) {
    start_pts.push_back(initial_traj->evaluateDeBoor(tc));
  }

  dt = initial_traj->getKnotSpan();
  sn = ceil((t_mp - t_e) / dt);
  dt = (t_mp - t_e) / sn;
  // std::cout << "dt: " << dt << std::endl;
  // std::cout << "sn: " << sn << std::endl;
  // std::cout << "t_m: " << t_m << std::endl;
  // std::cout << "t_mp: " << t_mp << std::endl;
  // std::cout << "t_s: " << t_s << std::endl;
  // std::cout << "t_e: " << t_e << std::endl;

  if (dt > 1e-4) {
    for (double tc = t_e; tc <= t_mp + 1e-4; tc += dt) {
      end_pts.push_back(initial_traj->evaluateDeBoor(tc));
    }
  } else {
    end_pts.push_back(initial_traj->evaluateDeBoor(t_mp));
  }
}

// !SECTION

void FastPlannerManager::planYaw(const Eigen::Vector3d& start_yaw) {
  auto t1 = ros::Time::now();
  // calculate waypoints of heading

  auto& pos = local_data_.position_traj_;
  double duration = pos.getTimeSum();

  double dt_yaw = 0.3;
  int seg_num = ceil(duration / dt_yaw);
  dt_yaw = duration / seg_num;

  const double forward_t = 2.0;
  double last_yaw = start_yaw(0);
  vector<Eigen::Vector3d> waypts;
  vector<int> waypt_idx;

  // seg_num -> seg_num - 1 points for constraint excluding the boundary states

  for (int i = 0; i < seg_num; ++i) {
    double tc = i * dt_yaw;
    Eigen::Vector3d pc = pos.evaluateDeBoorT(tc);
    double tf = min(duration, tc + forward_t);
    Eigen::Vector3d pf = pos.evaluateDeBoorT(tf);
    Eigen::Vector3d pd = pf - pc;

    Eigen::Vector3d waypt;
    if (pd.norm() > 1e-6) {
      waypt(0) = atan2(pd(1), pd(0));
      waypt(1) = waypt(2) = 0.0;
      calcNextYaw(last_yaw, waypt(0));
    } else {
      waypt = waypts.back();
    }
    last_yaw = waypt(0);
    waypts.push_back(waypt);
    waypt_idx.push_back(i);
  }

  // calculate initial control points with boundary state constraints

  Eigen::MatrixXd yaw(seg_num + 3, 1);
  yaw.setZero();

  Eigen::Matrix3d states2pts;
  states2pts << 1.0, -dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw, 1.0, 0.0, -(1 / 6.0) * dt_yaw * dt_yaw,
      1.0, dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw;
  yaw.block(0, 0, 3, 1) = states2pts * start_yaw;

  Eigen::Vector3d end_v = local_data_.velocity_traj_.evaluateDeBoorT(duration - 0.1);
  Eigen::Vector3d end_yaw(atan2(end_v(1), end_v(0)), 0, 0);
  calcNextYaw(last_yaw, end_yaw(0));
  yaw.block(seg_num, 0, 3, 1) = states2pts * end_yaw;

  // solve
  bspline_optimizers_[1]->setWaypoints(waypts, waypt_idx);
  int cost_func = BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::WAYPOINTS |
                  BsplineOptimizer::START | BsplineOptimizer::END;

  vector<Eigen::Vector3d> start = { Eigen::Vector3d(start_yaw[0], 0, 0),
    Eigen::Vector3d(start_yaw[1], 0, 0), Eigen::Vector3d(start_yaw[2], 0, 0) };
  vector<Eigen::Vector3d> end = { Eigen::Vector3d(end_yaw[0], 0, 0),
    Eigen::Vector3d(end_yaw[1], 0, 0), Eigen::Vector3d(end_yaw[2], 0, 0) };
  bspline_optimizers_[1]->setBoundaryStates(start, end);
  bspline_optimizers_[1]->optimize(yaw, dt_yaw, cost_func, 1, 1);

  // update traj info
  local_data_.yaw_traj_.setUniformBspline(yaw, pp_.bspline_degree_, dt_yaw);
  local_data_.yawdot_traj_ = local_data_.yaw_traj_.getDerivative();
  local_data_.yawdotdot_traj_ = local_data_.yawdot_traj_.getDerivative();

  vector<double> path_yaw;
  for (int i = 0; i < waypts.size(); ++i) path_yaw.push_back(waypts[i][0]);
  plan_data_.path_yaw_ = path_yaw;
  plan_data_.dt_yaw_ = dt_yaw;
  plan_data_.dt_yaw_path_ = dt_yaw;

  std::cout << "yaw time: " << (ros::Time::now() - t1).toSec() << std::endl;
}

void FastPlannerManager::planYawExplore(const Eigen::Vector3d& start_yaw, const double& end_yaw,
    bool lookfwd, const double& relax_time) {
  const int seg_num = 12;
  double dt_yaw = local_data_.duration_ / seg_num;  // time of B-spline segment
  Eigen::Vector3d start_yaw3d = start_yaw;
  std::cout << "dt_yaw: " << dt_yaw << ", start yaw: " << start_yaw3d.transpose()
            << ", end: " << end_yaw << std::endl;

  while (start_yaw3d[0] < -M_PI) start_yaw3d[0] += 2 * M_PI;
  while (start_yaw3d[0] > M_PI) start_yaw3d[0] -= 2 * M_PI;
  double last_yaw = start_yaw3d[0];

  // Yaw traj control points
  Eigen::MatrixXd yaw(seg_num + 3, 1);
  yaw.setZero();

  // Initial state
  Eigen::Matrix3d states2pts;
  states2pts << 1.0, -dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw, 1.0, 0.0, -(1 / 6.0) * dt_yaw * dt_yaw,
      1.0, dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw;
  yaw.block<3, 1>(0, 0) = states2pts * start_yaw3d;

  // Add waypoint constraints if look forward is enabled
  vector<Eigen::Vector3d> waypts;
  vector<int> waypt_idx;
  if (lookfwd) {
    const double forward_t = 2.0;
    const int relax_num = relax_time / dt_yaw;
    for (int i = 1; i < seg_num - relax_num; ++i) {
      double tc = i * dt_yaw;
      Eigen::Vector3d pc = local_data_.position_traj_.evaluateDeBoorT(tc);
      double tf = min(local_data_.duration_, tc + forward_t);
      Eigen::Vector3d pf = local_data_.position_traj_.evaluateDeBoorT(tf);
      Eigen::Vector3d pd = pf - pc;
      Eigen::Vector3d waypt;
      if (pd.norm() > 1e-6) {
        waypt(0) = atan2(pd(1), pd(0));
        waypt(1) = waypt(2) = 0.0;
        calcNextYaw(last_yaw, waypt(0));
      } else
        waypt = waypts.back();

      last_yaw = waypt(0);
      waypts.push_back(waypt);
      waypt_idx.push_back(i);
    }
  }
  // Final state
  Eigen::Vector3d end_yaw3d(end_yaw, 0, 0);
  calcNextYaw(last_yaw, end_yaw3d(0));
  yaw.block<3, 1>(seg_num, 0) = states2pts * end_yaw3d;

  // Debug rapid change of yaw
  if (fabs(start_yaw3d[0] - end_yaw3d[0]) >= M_PI) {
    ROS_ERROR("Yaw change rapidly!");
    std::cout << "start yaw: " << start_yaw3d[0] << ", " << end_yaw3d[0] << std::endl;
  }

  // // Interpolate start and end value for smoothness
  // for (int i = 1; i < seg_num; ++i)
  // {
  //   double tc = i * dt_yaw;
  //   Eigen::Vector3d waypt = (1 - double(i) / seg_num) * start_yaw3d + double(i) / seg_num *
  //   end_yaw3d;
  //   std::cout << "i: " << i << ", wp: " << waypt[0] << ", ";
  //   calcNextYaw(last_yaw, waypt(0));
  // }
  // std::cout << "" << std::endl;

  auto t1 = ros::Time::now();

  // Call B-spline optimization solver
  int cost_func = BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::START | BsplineOptimizer::END |
                  BsplineOptimizer::WAYPOINTS;
  vector<Eigen::Vector3d> start = { Eigen::Vector3d(start_yaw3d[0], 0, 0),
    Eigen::Vector3d(start_yaw3d[1], 0, 0), Eigen::Vector3d(start_yaw3d[2], 0, 0) };
  vector<Eigen::Vector3d> end = { Eigen::Vector3d(end_yaw3d[0], 0, 0), Eigen::Vector3d(0, 0, 0) };
  bspline_optimizers_[1]->setBoundaryStates(start, end);
  bspline_optimizers_[1]->setWaypoints(waypts, waypt_idx);
  bspline_optimizers_[1]->optimize(yaw, dt_yaw, cost_func, 1, 1);

  // std::cout << "2: " << (ros::Time::now() - t1).toSec() << std::endl;

  // Update traj info
  local_data_.yaw_traj_.setUniformBspline(yaw, 3, dt_yaw);
  local_data_.yawdot_traj_ = local_data_.yaw_traj_.getDerivative();
  local_data_.yawdotdot_traj_ = local_data_.yawdot_traj_.getDerivative();
  plan_data_.dt_yaw_ = dt_yaw;

  // plan_data_.path_yaw_ = path;
  // plan_data_.dt_yaw_path_ = dt_yaw * subsp;
}

void FastPlannerManager::calcNextYaw(const double& last_yaw, double& yaw) {
  // round yaw to [-PI, PI]
  double round_last = last_yaw;
  while (round_last < -M_PI) {
    round_last += 2 * M_PI;
  }
  while (round_last > M_PI) {
    round_last -= 2 * M_PI;
  }

  double diff = yaw - round_last;
  if (fabs(diff) <= M_PI) {
    yaw = last_yaw + diff;
  } else if (diff > M_PI) {
    yaw = last_yaw + diff - 2 * M_PI;
  } else if (diff < -M_PI) {
    yaw = last_yaw + diff + 2 * M_PI;
  }
}

}  // namespace fast_planner
