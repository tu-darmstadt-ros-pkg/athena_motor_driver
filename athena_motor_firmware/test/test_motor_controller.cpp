#include "motor_controller.h"
#include <fstream>
#include <gtest/gtest.h>
#include <iostream>

#include <deque>
#include <random>

uint32_t simulated_micros = 0;
uint32_t simulated_millis = 0;

DummySerial Serial;

HardwareSerialIMXRT dummy_serial;

std::shared_ptr<MotorComm> front_comm;
std::shared_ptr<MotorComm> rear_comm;

struct MotorState {
  float position = 0;
  float velocity = 0;
  float applied_torque = 0;
};

struct StatusDelayItem {
  uint32_t timestamp_ms;
  MotorState fl, fr, rl, rr;
  float robot_velocity;
};

struct PhysicsSim {
  MotorState fl, fr, rl, rr;
  float robot_velocity = 0;

  // Non-idealities
  std::deque<StatusDelayItem> history;
  uint32_t transport_delay_ms = 2;

  std::mt19937 gen{ 42 };
  std::normal_distribution<float> noise_dist{ 0.0f, 0.1f }; // Higher noise

  // Physical constants
  float robot_mass = 45.0f;    // kg
  float wheel_radius = 0.075f; // m
  float track_inertia = 0.1f;  // 5x lower than before
  float dt = 0.0005f;          // 0.5ms

  // Motor constants (Back-EMF simulation)
  float motor_max_omega = 50.0f; // rad/s (roughly 500 RPM)

  // Friction parameters
  float mu_static = 0.9f;
  float mu_dynamic = 0.7f;
  float mu_stair_slip = 0.1f;
  float mu_stair_hold = 0.8f;

  float rolling_resistance = 145.0f;
  float damping_coeff = 220.0f;

  bool stairs_mode = false;
  bool slipping_on_stairs = false;

  float max_oscillation = 0;

  void step()
  {
    // Torque is reduced by back-EMF as speed increases
    auto apply_back_emf = [&]( float torque, float omega ) {
      float speed_factor = 1.0f - std::abs( omega ) / motor_max_omega;
      if ( speed_factor < 0 )
        speed_factor = 0;
      // Back EMF only restricts torque in direction of motion
      if ( torque * omega > 0 )
        return torque * speed_factor;
      return torque;
    };

    float f_left = apply_back_emf( fl.applied_torque, fl.velocity ) +
                   apply_back_emf( rl.applied_torque, rl.velocity );
    float f_right = apply_back_emf( fr.applied_torque, fr.velocity ) +
                    apply_back_emf( rr.applied_torque, rr.velocity );

    float v_track_l = fl.velocity * wheel_radius;
    float v_track_r = -fr.velocity * wheel_radius;

    auto calc_traction = [&]( float v_track, float forward_torque ) {
      float N_side = ( robot_mass * 9.81f ) / 2.0f;
      float max_static_force = mu_static * N_side;
      float dynamic_force = mu_dynamic * N_side;

      if ( stairs_mode ) {
        if ( std::abs( v_track - robot_velocity ) > 0.3f )
          slipping_on_stairs = true;
        else if ( std::abs( v_track - robot_velocity ) < 0.05f )
          slipping_on_stairs = false;
        float mu = slipping_on_stairs ? mu_stair_slip : mu_stair_hold;
        max_static_force = dynamic_force = mu * N_side;
      }

      float slip_vel = v_track - robot_velocity;
      float traction_force = slip_vel * ( dynamic_force / 0.05f );
      if ( std::abs( traction_force ) > max_static_force )
        traction_force = std::copysign( dynamic_force, traction_force );
      return traction_force;
    };

    float F_l = calc_traction( v_track_l, f_left );
    float F_r = calc_traction( v_track_r, -f_right );

    float F_res =
        std::copysign( rolling_resistance, robot_velocity ) + robot_velocity * damping_coeff;
    if ( std::abs( robot_velocity ) < 0.01f && std::abs( F_l + F_r ) < rolling_resistance )
      F_res = F_l + F_r;

    float robot_accel = ( F_l + F_r - F_res ) / robot_mass;
    robot_velocity += robot_accel * dt;

    fl.velocity += ( f_left - F_l * wheel_radius ) / track_inertia * dt;
    fr.velocity += ( f_right + F_r * wheel_radius ) / track_inertia * dt;
    rl.velocity = fl.velocity;
    rr.velocity = fr.velocity;

    fl.position += fl.velocity * dt;
    fr.position += fr.velocity * dt;
    rl.position += rl.velocity * dt;
    rr.position += rr.velocity * dt;

    if ( simulated_micros % 1000 == 0 ) {
      history.push_back( { simulated_millis, fl, fr, rl, rr, robot_velocity } );
      // Keep history for jitter/delay simulation (2-4ms)
      uint32_t jittery_delay = transport_delay_ms + ( simulated_millis % 3 );
      while ( history.size() > jittery_delay + 1 ) history.pop_front();
    }
  }

  StatusDelayItem getDelayedState()
  {
    if ( history.empty() )
      return { simulated_millis, fl, fr, rl, rr, robot_velocity };
    auto state = history.front(); // Use oldest
    state.fl.velocity += noise_dist( gen );
    state.fr.velocity += noise_dist( gen );
    auto quantize = []( float p ) {
      return std::round( p * 16384.0f / ( 2 * M_PI ) ) * ( 2 * M_PI ) / 16384.0f;
    };
    state.fl.position = quantize( state.fl.position );
    state.fr.position = quantize( state.fr.position );
    return state;
  }
};

PhysicsSim sim;

//! Simulates cutting and restoring the motor power, e.g., using the e-stop
struct PowerSim {
  static constexpr uint32_t ENCODER_DELAY_MS = 160; // As recorded on the robot
  bool powered = true;
  uint32_t power_on_ms = 0;
  float encoder_offset_left = 0.1f; // Position is relative to a different zero after a power cycle
  float encoder_offset_right = 0.1f;

  void restore( float offset_left, float offset_right )
  {
    powered = true;
    power_on_ms = simulated_millis;
    encoder_offset_left = offset_left;
    encoder_offset_right = offset_right;
  }

  bool encoderReady() const
  {
    return power_on_ms == 0 || simulated_millis - power_on_ms >= ENCODER_DELAY_MS;
  }
};

PowerSim power;
MotorCommCommand last_left_command;

MotorComm::MotorComm( HardwareSerialIMXRT *serial, int direction_pin, MotorType type )
    : serial_( serial ), direction_pin_( direction_pin ), type_( type )
{
}

MotorCommStatus MotorComm::readStatus() { return MotorCommStatus{}; }

void MotorComm::writeData( const uint8_t *data, size_t size ) { }

void MotorComm::sendReceive( const MotorCommCommand &left_command,
                             const MotorCommCommand &right_command, MotorCommStatus &left_status,
                             MotorCommStatus &right_status )
{
  last_left_command = left_command;
  if ( !power.powered ) {
    sim.fl.applied_torque = sim.fr.applied_torque = 0;
    sim.rl.applied_torque = sim.rr.applied_torque = 0;
    left_status = right_status = {};
    return;
  }

  MotorState *ml = nullptr;
  MotorState *mr = nullptr;

  if ( this == front_comm.get() ) {
    ml = &sim.fl;
    mr = &sim.fr;
  } else {
    ml = &sim.rl;
    mr = &sim.rr;
  }

  // Commands apply immediately (with jitter/latency it would be better to delay this too,
  // but motor drivers usually have low TX latency).
  auto compute_torque = []( const MotorCommCommand &command, const MotorState &state ) {
    if ( command.mode != MotorMode::FOC )
      return -state.velocity * 2.0f;
    return command.torque + command.k_w * ( command.velocity - state.velocity );
  };
  ml->applied_torque = compute_torque( left_command, *ml );
  mr->applied_torque = compute_torque( right_command, *mr );

  // Status is delayed
  auto delayed = sim.getDelayedState();
  MotorState *dml = ( this == front_comm.get() ) ? &delayed.fl : &delayed.rl;
  MotorState *dmr = ( this == front_comm.get() ) ? &delayed.fr : &delayed.rr;

  left_status.valid = true;
  left_status.motor_id = left_command.motor_id;
  left_status.mode = left_command.mode;
  // The motors already send valid replies with position 0 before the encoder is ready
  left_status.position = power.encoderReady() ? dml->position + power.encoder_offset_left : 0;
  left_status.velocity_high = dml->velocity;

  right_status.valid = true;
  right_status.motor_id = right_command.motor_id;
  right_status.mode = right_command.mode;
  right_status.position = power.encoderReady() ? dmr->position + power.encoder_offset_right : 0;
  right_status.velocity_high = dmr->velocity;
}

class MotorControllerTest : public ::testing::Test
{
protected:
  MotorController controller;
  std::ofstream log_file;

  void SetUp() override
  {
    front_comm = std::make_shared<MotorComm>( &dummy_serial, 1 );
    rear_comm = std::make_shared<MotorComm>( &dummy_serial, 0 );

    controller.init( front_comm, rear_comm );
    sim = PhysicsSim(); // Reset sim
    power = PowerSim();
    simulated_micros = 0;
    simulated_millis = 0;

    // Load params from params.yaml
    PIDGains vel_gains{ 5.0, 0.0, 0.0 };
    PIDGains pos_gains{ 5.0, 0.0, 0.0 };
    controller.setVelocityPIDGains( vel_gains, vel_gains );
    controller.setPositionPIDGains( pos_gains, pos_gains );
    controller.setVelocityFeedForwardGains( 0.4f, 2.5f, 0.4f, 2.5f );
    controller.setRotationalFeedForwardGains( 3.5f, 3.5f );

    std::string test_name = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    log_file.open( test_name + ".csv" );
    log_file << "time_ms,left_cmd_torque,right_cmd_torque,fl_vel,fr_vel,robot_vel\n";
  }

  void TearDown() override { log_file.close(); }

  void step( int ms = 1 )
  {
    bool debug = ::testing::Test::HasFailure();
    for ( int i = 0; i < ms; i++ ) {
      for ( int p = 0; p < 2; p++ ) {
        sim.step();
        simulated_micros += 500;
      }
      simulated_millis += 1;

      if ( simulated_millis % 2 == 0 ) {
        float v_before = sim.fl.velocity;
        controller.update();
        float v_after = sim.fl.velocity;
        // Track rapid oscillations (velocity changing direction or jumping)
        if ( simulated_millis > 500 ) { // Let it settle first
          sim.max_oscillation = std::max( sim.max_oscillation, std::abs( v_after - v_before ) );
        }
      }

      if ( debug && ( simulated_millis % 500 == 0 ) ) {
        std::cout << "t=" << simulated_millis << " fl_v=" << sim.fl.velocity
                  << " robot_v=" << sim.robot_velocity << " torque=" << sim.fl.applied_torque
                  << "\n";
      }

      log_file << simulated_millis << "," << sim.fl.applied_torque << "," << sim.fr.applied_torque
               << "," << sim.fl.velocity << "," << sim.fr.velocity << "," << sim.robot_velocity
               << "\n";
    }
  }
};

TEST_F( MotorControllerTest, NormalGroundMovement )
{
  // Send a velocity command
  MotorCommand cmd;
  cmd.mode = MotorCommand::MotorMode::VELOCITY;
  cmd.left = 5.0f; // rad/s
  cmd.right = 5.0f;
  controller.setCommand( cmd );

  // Simulate 4 seconds to allow settling with high dampening
  step( 4000 );

  // Check if velocities converge
  EXPECT_NEAR( sim.fl.velocity, 5.0f, 0.6f );
  EXPECT_NEAR( sim.fr.velocity, -5.0f, 0.6f );

  // Stop
  controller.stop();
  step( 2000 );

  EXPECT_NEAR( sim.fl.velocity, 0.0f, 0.5f );
  EXPECT_NEAR( sim.fr.velocity, 0.0f, 0.5f );
}

TEST_F( MotorControllerTest, StairClimbingSlip )
{
  // Start moving
  MotorCommand cmd;
  cmd.mode = MotorCommand::MotorMode::VELOCITY;
  cmd.left = 5.0f;
  cmd.right = 5.0f;
  controller.setCommand( cmd );

  step( 1000 );

  // Hit a stair (friction drops drastically)
  sim.stairs_mode = true;

  step( 500 );

  // Expected behaviour: motor may accelerate briefly due to slip,
  // but the controller should back off torque so it doesn't spin wildly out of control.
  // The peak torque shouldn't explode.
  EXPECT_LT( std::abs( sim.fl.applied_torque ), 30.0f );

  sim.stairs_mode = false;
  step( 2000 );

  // Should recover to normal speed
  EXPECT_NEAR( sim.fl.velocity, 5.0f, 0.6f );
}

TEST_F( MotorControllerTest, SlowStairClimbing )
{
  // Start moving slowly (0.15 m/s)
  MotorCommand cmd;
  cmd.mode = MotorCommand::MotorMode::VELOCITY;
  cmd.left = 2.0f;
  cmd.right = 2.0f;
  controller.setCommand( cmd );

  step( 1000 );

  // Hit a stair
  sim.stairs_mode = true;

  // Simulate some time
  step( 3000 );

  // Should NOT be slipping wildly (at 2 rad/s, track speed is 0.15 m/s, below slip threshold of 0.3)
  EXPECT_FALSE( sim.slipping_on_stairs );
  EXPECT_NEAR( sim.fl.velocity, 2.0f, 0.5f );
  EXPECT_GT( sim.robot_velocity, 0.1f ); // Making progress
}

TEST_F( MotorControllerTest, RotationalFeedForwardOnlyWhenTurning )
{
  // Compares the commanded torque with and without rotational feed-forward right after the launch
  auto launch_torque = [this]( float left, float right, float rotational_k_s ) {
    sim = PhysicsSim();
    controller = MotorController();
    controller.init( front_comm, rear_comm );
    PIDGains gains{ 5.0, 0.0, 0.0 };
    controller.setVelocityPIDGains( gains, gains );
    controller.setPositionPIDGains( gains, gains );
    controller.setVelocityFeedForwardGains( 0.4f, 2.5f, 0.4f, 2.5f );
    controller.setRotationalFeedForwardGains( rotational_k_s, rotational_k_s );
    controller.setCommand( MotorCommand::Velocity( 0, 0 ) );
    step( 100 );
    controller.setCommand( MotorCommand::Velocity( left, right ) );
    step( 100 );
    EXPECT_EQ( last_left_command.mode, MotorMode::FOC );
    return std::abs( sim.fl.applied_torque );
  };

  // Straight in both directions: Must not be affected by the rotational gain
  EXPECT_NEAR( launch_torque( 5, 5, 2.0f ), launch_torque( 5, 5, 0.0f ), 0.2f );
  EXPECT_NEAR( launch_torque( -5, -5, 2.0f ), launch_torque( -5, -5, 0.0f ), 0.2f );
  // Turning in place in both directions: Needs the additional torque
  EXPECT_GT( launch_torque( -5, 5, 2.0f ), launch_torque( -5, 5, 0.0f ) + 0.5f );
  EXPECT_GT( launch_torque( 5, -5, 2.0f ), launch_torque( 5, -5, 0.0f ) + 0.5f );
}

TEST_F( MotorControllerTest, RotationalFeedForwardFadesInWhileSteering )
{
  // Only the rotational feed-forward remains
  controller.setVelocityPIDGains( PIDGains{ 0, 0, 0 }, PIDGains{ 0, 0, 0 } );
  controller.setVelocityFeedForwardGains( 0.0f, 0.0f, 0.0f, 0.0f );
  controller.setRotationalFeedForwardGains( 3.5f, 3.5f );
  auto left_torque = [this]( float left, float right ) {
    controller.setCommand( MotorCommand::Velocity( left, right ) );
    step( 2000 );
    return controller.update().front_left.target_torque;
  };
  EXPECT_NEAR( left_torque( 5, 5 ), 0.0f, 0.01f );
  EXPECT_NEAR( left_torque( 5, 2.5 ), 1.75f, 0.01f ); // Faster track in a curve
  EXPECT_NEAR( left_torque( 2.5, 5 ), 0.0f, 0.01f );  // Slower track is pulled along
  EXPECT_NEAR( left_torque( 5, -5 ), 3.5f, 0.01f );
  EXPECT_NEAR( left_torque( -5, 5 ), -3.5f, 0.01f );

  // Steering until the right track runs backwards must not step the torque of the left track
  float last_torque = left_torque( 5, 5 );
  controller.setCommand( MotorCommand::Velocity( 5, -5 ) );
  for ( int i = 0; i < 1500; ++i ) {
    step();
    const float torque = last_left_command.mode == MotorMode::FOC ? last_left_command.torque : 0;
    // Nothing is commanded below MIN_TORQUE
    EXPECT_LT( std::abs( torque - last_torque ), MotorController::MIN_TORQUE + 0.05f )
        << "at " << i << "ms";
    last_torque = torque;
  }
  EXPECT_NEAR( last_torque, 3.5f, 0.01f );
}

TEST_F( MotorControllerTest, RestartDoesNotReuseBrakingTorque )
{
  // Rotational feed-forward would mask the stale torque if it was wrongly applied
  controller.setRotationalFeedForwardGains( 0.0f, 0.0f );
  controller.setCommand( MotorCommand::Velocity( 5, 5 ) );
  step( 2000 );
  controller.setCommand( MotorCommand::Velocity( 0, 0 ) );
  step( 1500 );

  // Restart in the same direction: After the controller switched to velocity control (~17ms), the
  // output must build up in driving direction instead of starting from the last braking torque
  controller.setCommand( MotorCommand::Velocity( 5, 5 ) );
  step( 20 );
  for ( int i = 0; i < 100; ++i ) {
    step();
    EXPECT_GE( controller.debugData().left_velocity_pid.output, 0.0f ) << "at " << i << "ms";
    EXPECT_LE( controller.debugData().right_velocity_pid.output, 0.0f ) << "at " << i << "ms";
  }
}

TEST_F( MotorControllerTest, FrictionFeedForwardIsContinuous )
{
  // Without feedback gains only the feed-forward remains
  PIDController pid( 0, 0, 0, -30, 30 );
  pid.setFeedForwardGains( 0.0f, 1.2f );
  pid.computeTorque( 0, 0 );
  auto output = [&]( float goal ) {
    simulated_micros += 2000;
    return pid.computeTorque( goal, 0 );
  };
  EXPECT_LT( output( 0.11f ), 0.3f ); // No step when leaving the dead zone
  EXPECT_GT( output( -0.11f ), -0.3f );
  EXPECT_FLOAT_EQ( output( 1.0f ), 1.2f ); // Full friction compensation once moving
  EXPECT_FLOAT_EQ( output( -1.0f ), -1.2f );
}

TEST_F( MotorControllerTest, NoTorqueAfterPowerIsRestored )
{
  controller.setCommand( MotorCommand::Velocity( 0, 0 ) );
  step( 1000 );
  power.powered = false;
  step( 500 );
  power.restore( 0.21f, 0.37f ); // Positions recorded when the power was restored on the robot
  for ( int i = 0; i < 2000; ++i ) {
    step();
    ASSERT_NE( last_left_command.mode, MotorMode::FOC ) << "at " << i << "ms";
    ASSERT_NEAR( sim.fl.applied_torque, 0.0f, 0.01f ) << "at " << i << "ms";
    ASSERT_NEAR( sim.fr.applied_torque, 0.0f, 0.01f ) << "at " << i << "ms";
  }
  // Has to be able to drive afterwards
  controller.setCommand( MotorCommand::Velocity( 5, 5 ) );
  step( 3000 );
  EXPECT_NEAR( sim.fl.velocity, 5.0f, 0.6f );
  EXPECT_NEAR( sim.fr.velocity, -5.0f, 0.6f );
}

TEST_F( MotorControllerTest, EStopWhileDrivingStartsFreshAfterwards )
{
  float fresh_start_torque = 0;
  step( 100 );
  controller.setCommand( MotorCommand::Velocity( 5, 5 ) );
  for ( int i = 0; i < 300; ++i ) {
    step();
    fresh_start_torque = std::max( fresh_start_torque, last_left_command.torque );
  }
  step( 2000 );
  // Joystick is still pushed forward while the power is cut and restored
  power.powered = false;
  step( 1000 );
  power.restore( 0.21f, 0.37f );
  for ( int i = 0; i < 600; ++i ) {
    step();
    ASSERT_GE( last_left_command.torque, 0.0f ) << "at " << i << "ms";
    ASSERT_LE( last_left_command.torque, fresh_start_torque + 0.5f ) << "at " << i << "ms";
  }
}

TEST_F( MotorControllerTest, ResumeAfterStopRampsFromStandstill )
{
  auto peak_launch_torque = [this]() {
    float peak = 0;
    controller.setCommand( MotorCommand::Velocity( 5, 5 ) );
    for ( int i = 0; i < 300; ++i ) {
      step();
      peak = std::max( peak, std::abs( last_left_command.torque ) );
    }
    return peak;
  };
  step( 100 );
  const float fresh_start_torque = peak_launch_torque();
  step( 2000 );
  controller.stop(); // Called by the main loop if there are no commands from the host
  step( 1000 );
  EXPECT_LT( peak_launch_torque(), fresh_start_torque + 0.5f );
}

TEST_F( MotorControllerTest, DoesNotReturnToOldPositionAfterStop )
{
  controller.setCommand( MotorCommand::Velocity( 0, 0 ) );
  step( 500 );
  controller.stop();
  step( 100 );
  for ( MotorState *motor : { &sim.fl, &sim.fr, &sim.rl, &sim.rr } ) motor->position += 0.5f;
  step( 100 );
  controller.setCommand( MotorCommand::Velocity( 0, 0 ) );
  for ( int i = 0; i < 500; ++i ) {
    step();
    ASSERT_NE( last_left_command.mode, MotorMode::FOC ) << "at " << i << "ms";
  }
}

TEST_F( MotorControllerTest, MotorDampingOnlyInVelocityMode )
{
  controller.setCommand( MotorCommand::Velocity( 5, 5 ) );
  step( 1500 );
  ASSERT_EQ( last_left_command.mode, MotorMode::FOC );
  EXPECT_FLOAT_EQ( last_left_command.k_w, MOTOR_DAMPING );
  // Damps around the measured velocity so it does not change the steady-state torque
  EXPECT_NEAR( last_left_command.velocity, sim.fl.velocity, 0.5f );

  // Torque commands have to be forwarded unmodified
  controller.setCommand( MotorCommand::Torque( 3, 3 ) );
  step( 500 );
  ASSERT_EQ( last_left_command.mode, MotorMode::FOC );
  EXPECT_FLOAT_EQ( last_left_command.k_w, 0.0f );
  EXPECT_FLOAT_EQ( last_left_command.torque, 3.0f );
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
