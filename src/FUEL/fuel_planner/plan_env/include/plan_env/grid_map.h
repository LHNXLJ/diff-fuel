#ifndef _GRID_MAP_
#define _GRID_MAP_

// FUEL GridMap facade for EGO MINCO traj_opt/dyn_a_star compatibility.
// This is not the full EGO GridMap mapping frontend; it forwards queries to FUEL SDFMap.

#include <memory>

#include <Eigen/Eigen>
#include <ros/ros.h>

#include <plan_env/sdf_map.h>

class GridMap {
public:
  typedef std::shared_ptr<GridMap> Ptr;
  typedef fast_planner::SDFMap::Ptr SDFMapPtr;

  GridMap() = default;
  explicit GridMap(const SDFMapPtr& map) : sdf_map_(map) {
  }

  void setMap(const SDFMapPtr& map) {
    sdf_map_ = map;
  }

  SDFMapPtr getSDFMap() const {
    return sdf_map_;
  }

  int getInflateOccupancy(const Eigen::Vector3d& pos) const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; assuming inflated occupancy is free.");
      return 0;
    }
    return sdf_map_->getInflateOccupancy(pos);
  }

  int getInflateOccupancy(const Eigen::Vector3i& id) const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; assuming inflated occupancy is free.");
      return 0;
    }
    return sdf_map_->getInflateOccupancy(id);
  }

  template <typename Derived>
  int getInflateOccupancy(const Eigen::MatrixBase<Derived>& pos) const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; assuming inflated occupancy is free.");
      return 0;
    }
    return sdf_map_->getInflateOccupancy(Eigen::Vector3d(pos.template cast<double>()));
  }

  int getOccupancy(const Eigen::Vector3d& pos) const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; assuming occupancy is free.");
      return 0;
    }
    return sdf_map_->getOccupancy(pos);
  }

  int getOccupancy(const Eigen::Vector3i& id) const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; assuming occupancy is free.");
      return 0;
    }
    return sdf_map_->getOccupancy(id);
  }

  template <typename Derived>
  int getOccupancy(const Eigen::MatrixBase<Derived>& pos) const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; assuming occupancy is free.");
      return 0;
    }
    return sdf_map_->getOccupancy(Eigen::Vector3d(pos.template cast<double>()));
  }

  double getResolution() const {
    if (!sdf_map_) {
      ROS_WARN_ONCE("[GridMap facade] SDFMap is not bound; using fallback resolution 0.1.");
      return 0.1;
    }
    return sdf_map_->getResolution();
  }

private:
  SDFMapPtr sdf_map_;
};

#endif
