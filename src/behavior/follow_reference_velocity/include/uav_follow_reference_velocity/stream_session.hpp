#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace uav_follow_reference_velocity {
// Execution contract only: no planner, ROS transport or motion publication.
// The AS2 plugin must supply real state/mode/lease evidence, not constants.
class StreamSession {
public:
  enum class Phase { IDLE, STARTING, STREAMING, STOPPING, STOPPED };
  enum class Output { QUIET, HOLD, SPEED, STOPPED };
  struct Config {
    double command_age=0.15, observation_age=0.3, state_age=0.2;
    double startup_timeout=2.0, stop_dwell=0.3, stop_speed=0.1;
    double max_norm=1.0;
    std::array<double,3> max_axes{{1,1,1}};
    std::string frame="odom";
  };
  struct Command {
    std::string session, frame;
    std::uint64_t revision=0, sequence=0;
    double computed=0, observed=0;
    std::array<double,3> velocity{{0,0,0}};
    bool safety_valid=false;
  };
  struct Evidence {
    double pose_stamp=0, twist_stamp=0, platform_stamp=0, mode_stamp=0;
    double actual_speed=0;
    bool flying=false, speed_mode=false, hold_mode=false, owns_motion=false;
  };

  explicit StreamSession(Config config):config_(config) {
    valid_config_=positive(config.command_age) && positive(config.observation_age) &&
      positive(config.state_age) && positive(config.startup_timeout) && positive(config.stop_dwell) &&
      positive(config.stop_speed) && positive(config.max_norm) && !config.frame.empty();
    for (double limit:config.max_axes) {valid_config_ &= positive(limit);}
  }
  bool start(const std::string & id, std::uint64_t revision, double ros, double wall,
             bool owns_motion) {
    if (!valid_config_ || id.empty() || revision==0 || !owns_motion || !positive(ros) ||
        !positive(wall) || (phase_!=Phase::IDLE && phase_!=Phase::STOPPED) ||
        (id==id_ && revision<=revision_)) {return false;}
    id_=id;revision_=revision;sequence_=0;received_=false;
    activation_=last_ros_=ros;last_wall_=wall;mode_confirmed_=false;mode_epoch_=0;started_wall_=clock_progress_wall_=wall;
    last_frame_wall_=wall;stop_since_=-1;reason_.clear();phase_=Phase::STARTING;
    return true;
  }
  bool accept(const Command & cmd, double ros, double wall) {
    if ((phase_!=Phase::STARTING && phase_!=Phase::STREAMING) || !mode_confirmed_ || !cmd.safety_valid ||
        cmd.session!=id_ || cmd.revision!=revision_ || cmd.frame!=config_.frame ||
        cmd.sequence==0 || cmd.sequence<=sequence_ || !positive(wall) || wall<last_frame_wall_ ||
        cmd.computed<activation_ || cmd.computed<mode_epoch_ || (received_ && (cmd.computed<command_.computed || cmd.observed<command_.observed)) ||
        !fresh(cmd.computed,ros,config_.command_age) ||
        !fresh(cmd.observed,ros,config_.observation_age) || cmd.observed>cmd.computed) {return false;}
    // Avoid rejecting certified boundary vectors through rounded double products.
    // Keep the configured bound strict; never rescale an accepted safety output.
    long double square=0;
    for (unsigned i=0;i<3;++i) {
      const double value=cmd.velocity[i];
      if (!std::isfinite(value) || std::abs(value)>config_.max_axes[i]) {return false;}
      square+=static_cast<long double>(value)*value;
    }
    if (!std::isfinite(square) || square>static_cast<long double>(config_.max_norm)*config_.max_norm) {return false;}
    command_=cmd;sequence_=cmd.sequence;received_=true;last_frame_wall_=wall;
    return true;
  }
  void cancel() {revoke("cancel requested");}
  void pause() {revoke("pause requires a new session after confirmed stop");}
  Output tick(double ros, double wall, const Evidence & e) {
    if (phase_==Phase::IDLE) {return Output::QUIET;}
    if (phase_==Phase::STOPPED) {return Output::STOPPED;}
    if (!positive(ros) || !positive(wall) || wall<last_wall_) {revoke("invalid clock");}
    if (ros<last_ros_) {revoke("ROS clock reversed");}
    if (ros>last_ros_) {clock_progress_wall_=wall;}
    last_ros_=ros;last_wall_=wall;
    if (wall-clock_progress_wall_>config_.state_age) {revoke("ROS clock frozen");}
    const bool clock_progressing=wall-clock_progress_wall_<=config_.state_age;
    const bool state_fresh=clock_progressing && fresh(e.pose_stamp,ros,config_.state_age) &&
      fresh(e.twist_stamp,ros,config_.state_age) && fresh(e.platform_stamp,ros,config_.state_age);
    const bool mode_fresh=fresh(e.mode_stamp,ros,config_.state_age);
    if (!e.owns_motion) {revoke("motion ownership lost");}
    if (!state_fresh || !e.flying) {revoke("state or platform unavailable");}
    if (phase_==Phase::STOPPING) {
      // A hold request or an Action terminal state alone is not confirmed stop.
      if (state_fresh && mode_fresh && e.hold_mode && std::isfinite(e.actual_speed) &&
          e.actual_speed>=0 && e.actual_speed<=config_.stop_speed) {
        if (stop_since_<0) {stop_since_=wall;stop_twist_begin_=e.twist_stamp;}
        if (wall-stop_since_>=config_.stop_dwell && e.twist_stamp-stop_twist_begin_>=config_.stop_dwell) {phase_=Phase::STOPPED;return Output::STOPPED;}
      } else {stop_since_=-1;}
      return e.owns_motion ? Output::HOLD : Output::QUIET;
    }
    if (phase_==Phase::STREAMING) {
      const char * expiry=!received_ ? "missing command" :
        !fresh(command_.computed,ros,config_.command_age) ? "computed command expired" :
        !fresh(command_.observed,ros,config_.observation_age) ? "source observation expired" :
        wall-last_frame_wall_>config_.command_age ? "command arrival gap expired" :
        !mode_fresh ? "control mode feedback expired" : !e.speed_mode ? "speed mode lost" : nullptr;
      if (expiry) {revoke(expiry);return Output::HOLD;}
    }
    if (phase_==Phase::STARTING && wall-started_wall_>config_.startup_timeout) {
      revoke("startup deadline");return Output::HOLD;
    }
    if (!mode_confirmed_ && mode_fresh && e.speed_mode) {
      mode_confirmed_=true;mode_epoch_=e.mode_stamp;received_=false;
      return Output::HOLD; // A new computation must follow mode acknowledgement.
    }
    if (!received_ || !mode_fresh || !e.speed_mode) {return Output::HOLD;}
    if (!fresh(command_.computed,ros,config_.command_age) ||
        !fresh(command_.observed,ros,config_.observation_age) ||
        wall-last_frame_wall_>config_.command_age) {return Output::HOLD;}
    phase_=Phase::STREAMING;
    return Output::SPEED;
  }
  double last_accept_wall() const {return last_frame_wall_;}
  Phase phase() const {return phase_;}
  const std::string & reason() const {return reason_;}
  const Command * command() const {
    return phase_==Phase::STREAMING && received_ ? &command_ : nullptr;
  }
private:
  static bool positive(double x) {return std::isfinite(x) && x>0;}
  static bool fresh(double stamp,double now,double age) {
    return positive(stamp) && positive(now) && stamp<=now && now-stamp<=age;
  }
  void revoke(const std::string & reason) {
    if (phase_==Phase::IDLE || phase_==Phase::STOPPED) {return;}
    if (phase_!=Phase::STOPPING) {reason_=reason;stop_since_=-1;}
    received_=false;phase_=Phase::STOPPING;
  }
  Config config_;
  bool valid_config_=false,received_=false,mode_confirmed_=false;
  Phase phase_=Phase::IDLE;
  std::string id_,reason_;
  std::uint64_t revision_=0,sequence_=0;
  double activation_=0,last_ros_=0,last_wall_=0,started_wall_=0;
  double clock_progress_wall_=0,last_frame_wall_=0,stop_since_=-1,stop_twist_begin_=0,mode_epoch_=0;
  Command command_;
};
}
