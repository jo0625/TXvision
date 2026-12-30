// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#include <algorithm>
#include "armor_tracker/tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/logger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <tuple>

namespace rm_auto_aim
{
Tracker::Tracker(double max_match_distance, double max_match_yaw_diff_, bool single_armor)
: tracking_thres(5),
  lost_time_thres(0.3),
  temp_lost_match_distance_growth(0.0),
  temp_lost_max_match_distance(max_match_distance),
  change_thres(20),
  stationary_center(false),
  tracker_state(LOST),
  tracked_id(std::string("")),
  last_tracked_id(std::string("")),
  tracked_armors_num(ArmorsNum::NORMAL_4),
  info_position_diff(DBL_MAX),
  info_yaw_diff(DBL_MAX),
  measurement(Eigen::VectorXd::Zero(4)),
  target_state(Eigen::VectorXd::Zero(9)),
  dz(0.0),
  another_r(0.2),
  single_armor_(single_armor),
  max_match_distance_(max_match_distance),
  max_match_yaw_diff_(max_match_yaw_diff_),
  detect_count_(0),
  change_count_(0),
  lost_duration_sec_(0.0),
  last_yaw_(0.0)
{
}

void Tracker::reset()
{
  tracker_state = LOST;
  tracked_id.clear();
  last_tracked_id.clear();
  measurement.setZero();
  target_state.setZero();
  resetCounters();
  last_yaw_ = 0.0;
}

void Tracker::requestTargetChange()
{
  if (tracker_state == LOST) {
    resetCounters();
    last_yaw_ = 0.0;
    return;
  }
  tracker_state = CHANGE_TARGET;
  resetCounters();
  last_yaw_ = 0.0;
}

void Tracker::init(const Armors::SharedPtr & armors_msg)
{
  if (armors_msg->armors.empty()) {
    return;
  }

  // Simply choose the armor that is closest to image center
  double min_distance = DBL_MAX;
  tracked_armor = armors_msg->armors[0];
  for (const auto & armor : armors_msg->armors) {
    if (armor.distance_to_image_center < min_distance) {
      min_distance = armor.distance_to_image_center;
      tracked_armor = armor;
    }
  }

  initEKF(tracked_armor);
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "Init EKF!");

  tracked_id = tracked_armor.number;
  last_tracked_id = tracked_id;
  resetCounters();
  detect_count_ = 1;
  tracker_state = tracking_thres <= 1 ? TRACKING : DETECTING;

  updateArmorsNum(tracked_armor);
}

void Tracker::initChange(const Armor & armor_msg)
{
  initEKF(armor_msg);
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "Init EKF!");

  tracked_id = armor_msg.number;
  last_tracked_id = tracked_id;
  resetCounters();
  detect_count_ = 1;
  tracker_state = tracking_thres <= 1 ? TRACKING : DETECTING;

  updateArmorsNum(armor_msg);
}

void Tracker::update(const Armors::SharedPtr & armors_msg, double dt)
{
  // KF predict
  Eigen::VectorXd ekf_prediction = ekf.predict();
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF predict");

  bool matched = false;
  // Use KF prediction as default target state if no matched armor is found
  if (single_armor_) {
    target_state.head(6) = ekf_prediction;
  } else {
    target_state = ekf_prediction;
  }

  if (!armors_msg->armors.empty()) {
    // Find the closest armor with the same id
    Armor jump_armor;
    bool has_jump_armor = false;
    auto predicted_position = getArmorPositionFromState(ekf_prediction);
    double min_position_diff = DBL_MAX;
    double yaw_diff = DBL_MAX;
    double measured_yaw = 0.0;
    std::tuple<double, double, double, double, double, double> best_same_id_score{
      DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX};
    std::tuple<double, double, double, double, double, double> best_jump_score{
      DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX};
    int diff_count = 0;
    Armor diff_tracked_armor;
    std::tuple<double, double, double, double> best_diff_id_score{
      DBL_MAX, DBL_MAX, DBL_MAX, DBL_MAX};
    for (const auto & armor : armors_msg->armors) {
      // Only consider armors with the same id
      if (armor.number == tracked_id) {
        // Calculate the difference between the predicted position and the current armor position
        auto p = armor.pose.position;
        Eigen::Vector3d position_vec(p.x, p.y, p.z);
        double position_diff = (predicted_position - position_vec).norm();
        const double candidate_yaw =
          single_armor_ ? 0.0
                        : unwrapYaw(orientationToYaw(armor.pose.orientation), ekf_prediction(6));
        const double candidate_yaw_diff =
          single_armor_ ? 0.0 : std::abs(candidate_yaw - ekf_prediction(6));
        const auto score =
          std::make_tuple(position_diff, candidate_yaw_diff, p.x, p.y, p.z, candidate_yaw);
        if (score < best_same_id_score) {
          best_same_id_score = score;
          min_position_diff = position_diff;
          yaw_diff = candidate_yaw_diff;
          measured_yaw = candidate_yaw;
          tracked_armor = armor;
        }
        if (!single_armor_ && (candidate_yaw_diff > max_match_yaw_diff_ || position_diff >= max_match_distance_)) {
          const double max_r = std::max(0.25, std::max(target_state(8), another_r));
          const double center_xy_diff = std::hypot(
            p.x - ekf_prediction(0), p.y - ekf_prediction(2));
          const double z_jump_diff = std::abs(p.z - ekf_prediction(4));
          const bool jump_geometry_valid =
            (!stationary_center && tracker_state == TEMP_LOST && lost_duration_sec_ > 0.15) ||
            (center_xy_diff <= std::max(0.55, 2.2 * max_r) && z_jump_diff <= 0.13);
          if (jump_geometry_valid) {
            const auto jump_score = std::make_tuple(
              static_cast<double>(armor.distance_to_image_center), position_diff, candidate_yaw_diff,
              p.x, p.y, p.z);
            if (jump_score < best_jump_score) {
              best_jump_score = jump_score;
              jump_armor = armor;
              has_jump_armor = true;
            }
          }
        }
      } else if (tracker_state == CHANGE_TARGET) {
        // Count diff_armor
        diff_count += 1;
        // Calculate the difference between the predicted position and the current armor position
        auto p = armor.pose.position;
        Eigen::Vector3d position_vec(p.x, p.y, p.z);
        double position_diff = (predicted_position - position_vec).norm();
        const auto score = std::make_tuple(position_diff, p.x, p.y, p.z);
        if (score < best_diff_id_score) {
          best_diff_id_score = score;
          diff_tracked_armor = armor;
        }
      }
    }
    if (diff_count != 0) {
      initChange(diff_tracked_armor);
      return;
    }

    // Store tracker info
    info_position_diff = min_position_diff;
    info_yaw_diff = yaw_diff;

    const double effective_match_distance =
      (tracker_state == TEMP_LOST && (single_armor_ || !stationary_center))
        ? std::min(
            temp_lost_max_match_distance,
            max_match_distance_ + temp_lost_match_distance_growth * (lost_duration_sec_ + dt))
        : max_match_distance_;

    // Check if the distance and yaw difference of closest armor are within the threshold
    if (
      min_position_diff < effective_match_distance &&
      (single_armor_ || yaw_diff < max_match_yaw_diff_)) {
      // Matched armor found
      matched = true;
      auto p = tracked_armor.pose.position;
      // Update EKF
      last_yaw_ = measured_yaw;
      measurement = Eigen::Vector4d(p.x, p.y, p.z, measured_yaw);
      if (single_armor_) {
        target_state.head(6) = ekf.update(measurement.head(3));
      } else {
        target_state = ekf.update(measurement);
      }
      RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF update");
    } else if (!single_armor_ && has_jump_armor) {
      // Matched armor not found, and a same-id plate jumped in yaw while spinning
      matched = true;
      handleArmorJump(jump_armor, ekf_prediction(6));
    } else {
      // No matched armor found
      RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "No matched armor found!");
    }
  }

  // Keep the observed armor position unchanged when constraining the radius.
  if (!single_armor_ && stationary_center) {
    if (target_state(1) != 0.0 || target_state(3) != 0.0 || target_state(5) != 0.0) {
      target_state(1) = 0.0;
      target_state(3) = 0.0;
      target_state(5) = 0.0;
      ekf.setState(target_state);
    }
  }
  if (!single_armor_ && (target_state(8) < 0.12 || target_state(8) > 0.4)) {
    const double radius = target_state(8) < 0.12 ? 0.12 : 0.4;
    const double radius_change = radius - target_state(8);
    target_state(0) += radius_change * std::cos(target_state(6));
    target_state(2) += radius_change * std::sin(target_state(6));
    target_state(8) = radius;
    ekf.setState(target_state);
  }

  // Tracking state machine
  if (tracker_state == DETECTING) {
    if (matched) {
      detect_count_++;
      lost_duration_sec_ = 0.0;
      if (detect_count_ >= tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      lost_duration_sec_ += dt;
      if (lost_duration_sec_ > 0.10) {
        transitionToLost();
      }
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_duration_sec_ = dt;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      lost_duration_sec_ += dt;
      if (lost_duration_sec_ >= lost_time_thres) {
        transitionToLost();
      }
    } else {
      tracker_state = TRACKING;
      detect_count_ = 0;
      lost_duration_sec_ = 0.0;
      change_count_ = 0;
    }
  } else if (tracker_state == CHANGE_TARGET) {
    change_count_++;
    if (change_count_ >= change_thres) {
      tracker_state = TRACKING;
      change_count_ = 0;
    }
  }
}

void Tracker::initEKF(const Armor & a)
{
  double xa = a.pose.position.x;
  double ya = a.pose.position.y;
  double za = a.pose.position.z;
  const double yaw = single_armor_ ? 0.0 : orientationToYaw(a.pose.orientation);
  last_yaw_ = yaw;

  // Single-armor state is the observed plate; rotating state is the robot center.
  target_state = Eigen::VectorXd::Zero(9);
  double r = single_armor_ ? 0.0 : 0.2;
  double xc = xa + r * cos(yaw);
  double yc = ya + r * sin(yaw);
  dz = 0, another_r = r;
  target_state << xc, 0, yc, 0, za, 0, yaw, 0, r;

  if (single_armor_) {
    ekf.reset(target_state.head(6));
  } else {
    ekf.reset(target_state);
  }
}

void Tracker::updateArmorsNum(const Armor & armor)
{
  if (single_armor_) {
    tracked_armors_num = ArmorsNum::SINGLE_1;
  } else if (
    armor.type == "large" && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
    tracked_armors_num = ArmorsNum::BALANCE_2;
  } else if (tracked_id == "outpost") {
    tracked_armors_num = ArmorsNum::OUTPOST_3;
  } else {
    tracked_armors_num = ArmorsNum::NORMAL_4;
  }
}

void Tracker::handleArmorJump(const Armor & current_armor, double reference_yaw)
{
  const double raw_yaw = orientationToYaw(current_armor.pose.orientation);
  const double yaw = unwrapYaw(raw_yaw, reference_yaw);
  const double jump_yaw_delta = std::abs(angles::shortest_angular_distance(reference_yaw, yaw));
  const double prev_z = target_state(4);
  last_yaw_ = yaw;
  target_state(6) = yaw;
  updateArmorsNum(current_armor);
  // Only 4 armors has 2 radius and height
  if (tracked_armors_num == ArmorsNum::NORMAL_4) {
    constexpr double kOppositeJumpYawRad = 2.35619449;  // 135 deg: skipped 1 plate -> opposite same-pair plate
    constexpr double kMaxPhysicalDz = 0.105;            // physical high-low step cap (m)
    if (jump_yaw_delta >= kOppositeJumpYawRad && std::abs(dz) > 0.015) {
      // 180-deg jump lands on the same height/radius pair: preserve dz and radii
      if (std::abs(current_armor.pose.position.z - prev_z) <= 0.05) {
        target_state(4) = 0.5 * prev_z + 0.5 * current_armor.pose.position.z;
      }
    } else {
      const double raw_dz = std::clamp(
        prev_z - current_armor.pose.position.z, -kMaxPhysicalDz, kMaxPhysicalDz);
      if (std::abs(dz) > 0.02) {
        const double new_sign = (std::abs(raw_dz) > 0.015)
                                  ? ((raw_dz >= 0.0) ? 1.0 : -1.0)
                                  : ((dz >= 0.0) ? -1.0 : 1.0);
        const double new_mag = std::clamp(
          0.65 * std::abs(dz) + 0.35 * std::abs(raw_dz), 0.0, kMaxPhysicalDz);
        dz = new_sign * new_mag;
        target_state(4) = prev_z - dz;
      } else {
        dz = raw_dz;
        target_state(4) = prev_z - dz;
      }
      std::swap(target_state(8), another_r);
    }
  }
  RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "Armor jump!");

  // If position difference is larger than max_match_distance_,
  // take this case as the ekf diverged, reset the state
  auto p = current_armor.pose.position;
  Eigen::Vector3d current_p(p.x, p.y, p.z);
  Eigen::Vector3d infer_p = getArmorPositionFromState(target_state);
  if ((current_p - infer_p).norm() > max_match_distance_) {
    double r = target_state(8);
    target_state(0) = p.x + r * cos(yaw);  // xc
    target_state(1) = 0;                   // vxc
    target_state(2) = p.y + r * sin(yaw);  // yc
    target_state(3) = 0;                   // vyc
    target_state(4) = p.z;                 // za
    target_state(5) = 0;                   // vza
    if (std::abs(p.z - prev_z) > 0.105) {
      dz = 0.0;
    }
    RCLCPP_ERROR(rclcpp::get_logger("armor_tracker"), "Reset State!");
  }

  if (!single_armor_ && stationary_center) {
    target_state(1) = 0.0;
    target_state(3) = 0.0;
    target_state(5) = 0.0;
  }
  ekf.setState(target_state);
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion & q) const
{
  // Get armor yaw
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  return yaw;
}

double Tracker::unwrapYaw(double raw_yaw, double reference_yaw) const
{
  return reference_yaw + angles::shortest_angular_distance(reference_yaw, raw_yaw);
}

Eigen::Vector3d Tracker::getArmorPositionFromState(const Eigen::VectorXd & x)
{
  if (single_armor_) {
    return Eigen::Vector3d(x(0), x(2), x(4));
  }
  // Calculate predicted position of the current armor
  double xc = x(0), yc = x(2), za = x(4);
  double yaw = x(6), r = x(8);
  double xa = xc - r * cos(yaw);
  double ya = yc - r * sin(yaw);
  return Eigen::Vector3d(xa, ya, za);
}

void Tracker::resetCounters()
{
  detect_count_ = 0;
  change_count_ = 0;
  lost_duration_sec_ = 0.0;
}

void Tracker::transitionToLost()
{
  tracker_state = LOST;
  resetCounters();
  last_yaw_ = 0.0;
}

}  // namespace rm_auto_aim
