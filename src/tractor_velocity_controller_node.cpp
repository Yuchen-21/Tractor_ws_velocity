#include "tractor_can_adapter/MotorCommand.h"
#include "tractor_can_adapter/MotorFeedback.h"

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace {

double clampValue(double value, double lower, double upper) {
  return std::max(lower, std::min(value, upper));
}

double limitAbs(double value, double limit) {
  if (limit <= 0.0) {
    return value;
  }
  return clampValue(value, -limit, limit);
}

int32_t roundToInt32(double value) {
  if (!std::isfinite(value)) {
    return 0;
  }
  const double lower =
      static_cast<double>(std::numeric_limits<int32_t>::min());
  const double upper =
      static_cast<double>(std::numeric_limits<int32_t>::max());
  return static_cast<int32_t>(std::lround(clampValue(value, lower, upper)));
}

struct WheelFeedbackSample {
  WheelFeedbackSample() : valid(false), erpm(0.0), stamp() {}

  bool valid;
  double erpm;
  ros::Time stamp;
};

struct SideFeedback {
  SideFeedback() : valid(false), erpm(0.0) {}

  bool valid;
  double erpm;
};

}  // namespace

class TractorVelocityController {
 public:
  TractorVelocityController()
      : nh_(),
        private_nh_("~"),
        cmd_received_(false),
        control_rate_hz_(50.0),
        cmd_vel_timeout_s_(0.5),
        feedback_timeout_s_(0.5),
        publish_zero_on_start_(true),
        publish_zero_on_shutdown_(true),
        wheel_radius_m_(0.18),
        track_width_m_(0.8),
        gear_ratio_(1.0),
        motor_pole_pairs_(1.0),
        erpm_per_mps_override_(0.0),
        erpm_per_mps_(0.0),
        max_linear_speed_m_s_(1.0),
        max_angular_speed_rad_s_(1.5),
        max_wheel_speed_m_s_(1.5),
        max_wheel_erpm_(5000.0),
        max_erpm_delta_per_s_(12000.0),
        closed_loop_kp_(0.2),
        closed_loop_ki_(0.0),
        integral_limit_erpm_s_(5000.0),
        max_closed_loop_correction_erpm_(800.0),
        stop_integrator_when_target_zero_(true),
        require_feedback_for_closed_loop_(false),
        invert_local_left_feedback_(true),
        secondary_feedback_swap_sides_(true),
        secondary_feedback_invert_speed_(true),
        right_integral_erpm_s_(0.0),
        left_integral_erpm_s_(0.0),
        last_right_command_erpm_(0.0),
        last_left_command_erpm_(0.0),
        last_command_valid_(false) {}

  bool initialize() {
    loadParameters();
    if (!validateParameters()) {
      return false;
    }

    erpm_per_mps_ = computeErpmPerMps();

    command_pub_ =
        nh_.advertise<tractor_can_adapter::MotorCommand>(
            motor_command_topic_, 10);
    cmd_vel_sub_ = nh_.subscribe(
        cmd_vel_topic_, 10, &TractorVelocityController::cmdVelCallback, this);
    main_feedback_sub_ = nh_.subscribe(
        main_motor_feedback_topic_, 50,
        &TractorVelocityController::mainFeedbackCallback, this);
    secondary_feedback_sub_ = nh_.subscribe(
        secondary_motor_feedback_topic_, 50,
        &TractorVelocityController::secondaryFeedbackCallback, this);

    control_timer_ = nh_.createTimer(
        ros::Duration(1.0 / control_rate_hz_),
        &TractorVelocityController::controlTimerCallback, this);

    ROS_INFO("tractor_velocity_controller ready");
    ROS_INFO("cmd_vel=%s  motor_command=%s",
             cmd_vel_topic_.c_str(), motor_command_topic_.c_str());
    ROS_INFO("wheel_radius=%.3f m  track_width=%.3f m  erpm_per_mps=%.3f",
             wheel_radius_m_, track_width_m_, erpm_per_mps_);

    if (publish_zero_on_start_) {
      publishMotorCommand(0.0, 0.0);
    }
    return true;
  }

  void publishStop() {
    resetIntegrators();
    publishMotorCommand(0.0, 0.0);
  }

  bool publishZeroOnShutdown() const {
    return publish_zero_on_shutdown_;
  }

 private:
  void loadParameters() {
    private_nh_.param<std::string>("cmd_vel_topic",
                                   cmd_vel_topic_, "/cmd_vel");
    private_nh_.param<std::string>("motor_command_topic",
                                   motor_command_topic_,
                                   "/tractor/combined/motor_command");
    private_nh_.param<std::string>("main_motor_feedback_topic",
                                   main_motor_feedback_topic_,
                                   "/tractor/main/motor_feedback");
    private_nh_.param<std::string>("secondary_motor_feedback_topic",
                                   secondary_motor_feedback_topic_,
                                   "/tractor/secondary/motor_feedback");

    private_nh_.param("control_rate_hz", control_rate_hz_, 50.0);
    private_nh_.param("cmd_vel_timeout_s", cmd_vel_timeout_s_, 0.5);
    private_nh_.param("feedback_timeout_s", feedback_timeout_s_, 0.5);
    private_nh_.param("publish_zero_on_start",
                      publish_zero_on_start_, true);
    private_nh_.param("publish_zero_on_shutdown",
                      publish_zero_on_shutdown_, true);

    private_nh_.param("wheel_radius_m", wheel_radius_m_, 0.18);
    private_nh_.param("track_width_m", track_width_m_, 0.8);
    private_nh_.param("gear_ratio", gear_ratio_, 1.0);
    private_nh_.param("motor_pole_pairs", motor_pole_pairs_, 1.0);
    private_nh_.param("erpm_per_mps", erpm_per_mps_override_, 0.0);

    private_nh_.param("max_linear_speed_m_s",
                      max_linear_speed_m_s_, 1.0);
    private_nh_.param("max_angular_speed_rad_s",
                      max_angular_speed_rad_s_, 1.5);
    private_nh_.param("max_wheel_speed_m_s",
                      max_wheel_speed_m_s_, 1.5);
    private_nh_.param("max_wheel_erpm", max_wheel_erpm_, 5000.0);
    private_nh_.param("max_erpm_delta_per_s",
                      max_erpm_delta_per_s_, 12000.0);

    private_nh_.param("closed_loop_kp", closed_loop_kp_, 0.2);
    private_nh_.param("closed_loop_ki", closed_loop_ki_, 0.0);
    private_nh_.param("integral_limit_erpm_s",
                      integral_limit_erpm_s_, 5000.0);
    private_nh_.param("max_closed_loop_correction_erpm",
                      max_closed_loop_correction_erpm_, 800.0);
    private_nh_.param("stop_integrator_when_target_zero",
                      stop_integrator_when_target_zero_, true);
    private_nh_.param("require_feedback_for_closed_loop",
                      require_feedback_for_closed_loop_, false);

    private_nh_.param("invert_local_left_feedback",
                      invert_local_left_feedback_, true);
    private_nh_.param("secondary_feedback_swap_sides",
                      secondary_feedback_swap_sides_, true);
    private_nh_.param("secondary_feedback_invert_speed",
                      secondary_feedback_invert_speed_, true);
  }

  bool validateParameters() const {
    if (control_rate_hz_ <= 0.0) {
      ROS_ERROR("control_rate_hz must be positive");
      return false;
    }
    if (track_width_m_ <= 0.0) {
      ROS_ERROR("track_width_m must be positive");
      return false;
    }
    if (erpm_per_mps_override_ <= 0.0) {
      if (wheel_radius_m_ <= 0.0) {
        ROS_ERROR("wheel_radius_m must be positive");
        return false;
      }
      if (gear_ratio_ <= 0.0) {
        ROS_ERROR("gear_ratio must be positive");
        return false;
      }
      if (motor_pole_pairs_ <= 0.0) {
        ROS_ERROR("motor_pole_pairs must be positive");
        return false;
      }
    }
    if (cmd_vel_timeout_s_ < 0.0) {
      ROS_ERROR("cmd_vel_timeout_s must be >= 0");
      return false;
    }
    if (closed_loop_kp_ < 0.0 || closed_loop_ki_ < 0.0) {
      ROS_ERROR("closed_loop_kp and closed_loop_ki must be >= 0");
      return false;
    }
    return true;
  }

  double computeErpmPerMps() const {
    if (erpm_per_mps_override_ > 0.0) {
      return erpm_per_mps_override_;
    }
    const double pi = 3.14159265358979323846;
    const double wheel_rev_per_m = 1.0 / (2.0 * pi * wheel_radius_m_);
    return wheel_rev_per_m * 60.0 * gear_ratio_ * motor_pole_pairs_;
  }

  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& message) {
    last_cmd_ = *message;
    last_cmd_time_ = ros::Time::now();
    cmd_received_ = true;
  }

  void mainFeedbackCallback(
      const tractor_can_adapter::MotorFeedback::ConstPtr& message) {
    handleFeedback(*message, false);
  }

  void secondaryFeedbackCallback(
      const tractor_can_adapter::MotorFeedback::ConstPtr& message) {
    handleFeedback(*message, true);
  }

  void handleFeedback(const tractor_can_adapter::MotorFeedback& message,
                      bool secondary) {
    bool local_right = false;
    bool local_left = false;
    classifyMotorSide(message, &local_right, &local_left);
    if (!local_right && !local_left) {
      ROS_WARN_THROTTLE(1.0, "Unknown motor feedback side: vehicle=%s id=%u "
                        "side=%s",
                        message.vehicle.c_str(),
                        message.motor_id,
                        message.side.c_str());
      return;
    }

    double local_logical_erpm = message.erpm;
    if (local_left && invert_local_left_feedback_) {
      local_logical_erpm = -local_logical_erpm;
    }

    bool combined_right = local_right;
    double combined_erpm = local_logical_erpm;

    if (secondary) {
      if (secondary_feedback_swap_sides_) {
        combined_right = local_left;
      } else {
        combined_right = local_right;
      }
      if (secondary_feedback_invert_speed_) {
        combined_erpm = -combined_erpm;
      }
    }

    WheelFeedbackSample* sample = nullptr;
    if (secondary) {
      sample = combined_right ? &secondary_right_feedback_
                              : &secondary_left_feedback_;
    } else {
      sample = combined_right ? &main_right_feedback_
                              : &main_left_feedback_;
    }

    sample->valid = true;
    sample->erpm = combined_erpm;
    sample->stamp = message.header.stamp.isZero() ? ros::Time::now()
                                                  : message.header.stamp;
  }

  static void classifyMotorSide(
      const tractor_can_adapter::MotorFeedback& message,
      bool* local_right,
      bool* local_left) {
    if (message.motor_id == 1) {
      *local_right = true;
      return;
    }
    if (message.motor_id == 2) {
      *local_left = true;
      return;
    }
    if (message.side == "right") {
      *local_right = true;
    } else if (message.side == "left") {
      *local_left = true;
    }
  }

  void controlTimerCallback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    double dt = 0.0;
    if (!last_control_time_.isZero()) {
      dt = (now - last_control_time_).toSec();
      if (dt < 0.0) {
        dt = 0.0;
      }
    }
    last_control_time_ = now;

    double target_right_erpm = 0.0;
    double target_left_erpm = 0.0;
    computeTargets(now, &target_right_erpm, &target_left_erpm);

    SideFeedback right_feedback = averageFeedback(now, true);
    SideFeedback left_feedback = averageFeedback(now, false);

    double right_command_erpm = applyClosedLoop(
        target_right_erpm, right_feedback, dt, &right_integral_erpm_s_,
        "right");
    double left_command_erpm = applyClosedLoop(
        target_left_erpm, left_feedback, dt, &left_integral_erpm_s_,
        "left");

    right_command_erpm = limitAbs(right_command_erpm, max_wheel_erpm_);
    left_command_erpm = limitAbs(left_command_erpm, max_wheel_erpm_);

    applySlewLimit(dt, &right_command_erpm, &left_command_erpm);
    publishMotorCommand(right_command_erpm, left_command_erpm);
  }

  void computeTargets(const ros::Time& now,
                      double* right_erpm,
                      double* left_erpm) {
    geometry_msgs::Twist cmd;
    if (cmd_received_) {
      cmd = last_cmd_;
    }

    const bool cmd_stale =
        !cmd_received_ ||
        (cmd_vel_timeout_s_ > 0.0 &&
         (now - last_cmd_time_).toSec() > cmd_vel_timeout_s_);
    if (cmd_stale) {
      *right_erpm = 0.0;
      *left_erpm = 0.0;
      resetIntegrators();
      last_command_valid_ = false;
      return;
    }

    const double linear_x =
        limitAbs(cmd.linear.x, max_linear_speed_m_s_);
    const double angular_z =
        limitAbs(cmd.angular.z, max_angular_speed_rad_s_);

    double right_mps = linear_x + angular_z * track_width_m_ * 0.5;
    double left_mps = linear_x - angular_z * track_width_m_ * 0.5;

    const double max_abs_mps =
        std::max(std::abs(right_mps), std::abs(left_mps));
    if (max_wheel_speed_m_s_ > 0.0 &&
        max_abs_mps > max_wheel_speed_m_s_) {
      const double scale = max_wheel_speed_m_s_ / max_abs_mps;
      right_mps *= scale;
      left_mps *= scale;
    }

    *right_erpm = right_mps * erpm_per_mps_;
    *left_erpm = left_mps * erpm_per_mps_;

    const double max_abs_erpm =
        std::max(std::abs(*right_erpm), std::abs(*left_erpm));
    if (max_wheel_erpm_ > 0.0 && max_abs_erpm > max_wheel_erpm_) {
      const double scale = max_wheel_erpm_ / max_abs_erpm;
      *right_erpm *= scale;
      *left_erpm *= scale;
    }
  }

  SideFeedback averageFeedback(const ros::Time& now, bool right) const {
    const WheelFeedbackSample& main_sample =
        right ? main_right_feedback_ : main_left_feedback_;
    const WheelFeedbackSample& secondary_sample =
        right ? secondary_right_feedback_ : secondary_left_feedback_;

    double sum = 0.0;
    int count = 0;
    addFreshFeedback(now, main_sample, &sum, &count);
    addFreshFeedback(now, secondary_sample, &sum, &count);

    SideFeedback result;
    if (count > 0) {
      result.valid = true;
      result.erpm = sum / static_cast<double>(count);
    }
    return result;
  }

  void addFreshFeedback(const ros::Time& now,
                        const WheelFeedbackSample& sample,
                        double* sum,
                        int* count) const {
    if (!sample.valid) {
      return;
    }
    if (feedback_timeout_s_ > 0.0 &&
        (now - sample.stamp).toSec() > feedback_timeout_s_) {
      return;
    }
    *sum += sample.erpm;
    ++(*count);
  }

  double applyClosedLoop(double target_erpm,
                         const SideFeedback& feedback,
                         double dt,
                         double* integral,
                         const char* side_name) {
    if (std::abs(target_erpm) < 1e-6 &&
        stop_integrator_when_target_zero_) {
      *integral = 0.0;
    }

    if (!feedback.valid) {
      *integral = 0.0;
      if (require_feedback_for_closed_loop_) {
        ROS_WARN_THROTTLE(1.0, "No fresh %s wheel feedback; commanding zero",
                          side_name);
        return 0.0;
      }
      if (std::abs(target_erpm) > 1e-6) {
        ROS_WARN_THROTTLE(1.0, "No fresh %s wheel feedback; using open-loop "
                          "target ERPM",
                          side_name);
      }
      return target_erpm;
    }

    const double error = target_erpm - feedback.erpm;
    if (dt > 0.0 && closed_loop_ki_ > 0.0) {
      *integral += error * dt;
      *integral = limitAbs(*integral, integral_limit_erpm_s_);
    }

    double correction = closed_loop_kp_ * error + closed_loop_ki_ * (*integral);
    correction = limitAbs(correction, max_closed_loop_correction_erpm_);
    return target_erpm + correction;
  }

  void applySlewLimit(double dt,
                      double* right_command_erpm,
                      double* left_command_erpm) {
    if (!last_command_valid_ || dt <= 0.0 || max_erpm_delta_per_s_ <= 0.0) {
      last_right_command_erpm_ = *right_command_erpm;
      last_left_command_erpm_ = *left_command_erpm;
      last_command_valid_ = true;
      return;
    }

    const double max_delta = max_erpm_delta_per_s_ * dt;
    *right_command_erpm = last_right_command_erpm_ +
        limitAbs(*right_command_erpm - last_right_command_erpm_, max_delta);
    *left_command_erpm = last_left_command_erpm_ +
        limitAbs(*left_command_erpm - last_left_command_erpm_, max_delta);

    last_right_command_erpm_ = *right_command_erpm;
    last_left_command_erpm_ = *left_command_erpm;
  }

  void resetIntegrators() {
    right_integral_erpm_s_ = 0.0;
    left_integral_erpm_s_ = 0.0;
  }

  void publishMotorCommand(double right_erpm, double left_erpm) {
    tractor_can_adapter::MotorCommand message;
    message.header.stamp = ros::Time::now();
    message.command_type =
        tractor_can_adapter::MotorCommand::SPEED_ERPM;
    message.right = roundToInt32(right_erpm);
    message.left = roundToInt32(left_erpm);
    command_pub_.publish(message);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Publisher command_pub_;
  ros::Subscriber cmd_vel_sub_;
  ros::Subscriber main_feedback_sub_;
  ros::Subscriber secondary_feedback_sub_;
  ros::Timer control_timer_;

  std::string cmd_vel_topic_;
  std::string motor_command_topic_;
  std::string main_motor_feedback_topic_;
  std::string secondary_motor_feedback_topic_;

  geometry_msgs::Twist last_cmd_;
  ros::Time last_cmd_time_;
  ros::Time last_control_time_;
  bool cmd_received_;

  double control_rate_hz_;
  double cmd_vel_timeout_s_;
  double feedback_timeout_s_;
  bool publish_zero_on_start_;
  bool publish_zero_on_shutdown_;

  double wheel_radius_m_;
  double track_width_m_;
  double gear_ratio_;
  double motor_pole_pairs_;
  double erpm_per_mps_override_;
  double erpm_per_mps_;

  double max_linear_speed_m_s_;
  double max_angular_speed_rad_s_;
  double max_wheel_speed_m_s_;
  double max_wheel_erpm_;
  double max_erpm_delta_per_s_;

  double closed_loop_kp_;
  double closed_loop_ki_;
  double integral_limit_erpm_s_;
  double max_closed_loop_correction_erpm_;
  bool stop_integrator_when_target_zero_;
  bool require_feedback_for_closed_loop_;

  bool invert_local_left_feedback_;
  bool secondary_feedback_swap_sides_;
  bool secondary_feedback_invert_speed_;

  WheelFeedbackSample main_right_feedback_;
  WheelFeedbackSample main_left_feedback_;
  WheelFeedbackSample secondary_right_feedback_;
  WheelFeedbackSample secondary_left_feedback_;

  double right_integral_erpm_s_;
  double left_integral_erpm_s_;
  double last_right_command_erpm_;
  double last_left_command_erpm_;
  bool last_command_valid_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "tractor_velocity_controller");

  TractorVelocityController node;
  if (!node.initialize()) {
    return 1;
  }

  ros::spin();

  if (node.publishZeroOnShutdown()) {
    node.publishStop();
    ros::Duration(0.1).sleep();
  }
  return 0;
}
