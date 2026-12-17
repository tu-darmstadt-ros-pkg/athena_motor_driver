#ifndef ATHENA_MOTOR_FIRMWARE_PID_CONTROLLER_H
#define ATHENA_MOTOR_FIRMWARE_PID_CONTROLLER_H

#include "athena_motor_interface/athena_motor_interfaces.h"
#include <elapsedMillis.h>

//! Feed-forward torque to overcome static friction in the direction of the given velocity.
//! Fades in up to FRICTION_BLEND_VELOCITY as a torque step would slam the drivetrain through its backlash.
float staticFrictionTorque( float k_s, float velocity );

class PIDController
{
public:
  /*
   * @param max_output Maximum torque output (Nm). This should be set to the maximum torque you want to allow the controller to command.
   */
  PIDController( float kp, float ki, float kd, float min_output, float max_output );
  void setGains( float kp, float ki, float kd );
  void setOutputLimits( float min_output, float max_output );
  void setFeedForwardGains( float k_v, float k_s );
  void reset();

  //! Compute the torque required to reach the goal velocity
  float computeTorque( float goal, float current );

  const PIDDebugData &debugData() const { return debug_data_; }

private:
  PIDDebugData debug_data_;
  elapsedMicros elapsed_;
  float kp_;
  float ki_;
  float kd_;
  float max_output_;
  float min_output_;
  float integral_ = 0;
  float last_error_ = 0;
  bool first_compute_;
  // Feed-forward control parameters
  // k_v: Velocity gain - proportional to target velocity
  // k_s: Static friction gain - constant "push" to overcome static friction
  float feed_forward_k_v_ = 0.0f;
  float feed_forward_k_s_ = 0.0f;
};

#endif // ATHENA_MOTOR_FIRMWARE_PID_CONTROLLER_H