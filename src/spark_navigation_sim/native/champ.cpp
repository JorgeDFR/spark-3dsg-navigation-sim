#include <array>
#include <cmath>
#include <stdexcept>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <body_controller/body_controller.h>
#include <leg_controller/leg_controller.h>

namespace {

using Feet = std::array<std::array<float, 3>, 4>;

class LegTrajectory {
 public:
  LegTrajectory(const Feet& nominal, float linear_speed, float angular_speed)
      : nominal_(nominal),
        // Flat floor, 0.40 s stance and the upstream 0.25 s swing.
        config_(">>", false, 1.0f, linear_speed, linear_speed, angular_speed,
                0.0f, 0.035f, 0.0f, 0.40f, 0.0f),
        base_(config_), controller_(base_, 0), body_(base_) {
    if (!std::isfinite(linear_speed) || !std::isfinite(angular_speed) ||
        linear_speed <= 0.0f || angular_speed <= 0.0f) {
      throw std::invalid_argument("CHAMP speed limits must be positive finite floats");
    }
    // CHAMP measures its yaw lever arms from the nominal feet in the body frame.
    for (std::size_t leg = 0; leg < nominal_.size(); ++leg) {
      const auto& foot = nominal_[leg];
      base_.legs[leg]->hip.setTranslation(foot[0], foot[1], foot[2]);
    }
  }

  Feet offsets(float forward, float lateral, float yaw_rate, double dt) {
    elapsed_us_ += static_cast<champ::PhaseGenerator::Time>(std::lround(dt * 1e6));
    champ::Velocities velocity;
    velocity.linear.x = forward;
    velocity.linear.y = lateral;
    velocity.angular.z = yaw_rate;

    geometry::Transformation feet[4];
    for (std::size_t leg = 0; leg < nominal_.size(); ++leg) {
      feet[leg].X() = nominal_[leg][0];
      feet[leg].Y() = nominal_[leg][1];
      feet[leg].Z() = nominal_[leg][2];
    }
    // Issue yaw and lateral together even when their magnitudes cancel in
    // libchamp's phase-speed estimate. The nudge is below one micrometer/step.
    const float tangent = yaw_rate * base_.lf.center_to_nominal();
    if (forward == 0.0f && yaw_rate != 0.0f && lateral == -tangent) {
      velocity.linear.x = 1e-6f;
    }
    controller_.velocityCommand(feet, velocity, elapsed_us_);

    Feet result{};
    for (std::size_t leg = 0; leg < result.size(); ++leg) {
      result[leg] = {feet[leg].X() - nominal_[leg][0],
                     feet[leg].Y() - nominal_[leg][1],
                     feet[leg].Z() - nominal_[leg][2]};
      for (float axis : result[leg]) {
        if (!std::isfinite(axis)) {
          throw std::runtime_error("CHAMP produced a non-finite foot target");
        }
      }
    }
    return result;
  }

  Feet posture_offsets(float crouch) {
    champ::Pose pose;
    pose.position.z = -nominal_[0][2] - crouch;
    geometry::Transformation feet[4];
    body_.poseCommand(feet, pose);

    // The nominal feet are stored as the hip origins in this adapter.
    // BodyController returns hip-relative targets, so zero pose yields zero offsets.
    Feet result{};
    for (std::size_t leg = 0; leg < result.size(); ++leg) {
      result[leg] = {feet[leg].X(), feet[leg].Y(), feet[leg].Z()};
    }
    return result;
  }

 private:
  Feet nominal_;
  champ::GaitConfig config_;
  champ::QuadrupedBase base_;
  champ::LegController controller_;
  champ::BodyController body_;
  champ::PhaseGenerator::Time elapsed_us_ = 0;
};

}  // namespace

PYBIND11_MODULE(spark_champ, module) {
  pybind11::class_<LegTrajectory>(module, "LegTrajectory")
      .def(pybind11::init<const Feet&, float, float>())
      .def("offsets", &LegTrajectory::offsets)
      .def("posture_offsets", &LegTrajectory::posture_offsets);
}
