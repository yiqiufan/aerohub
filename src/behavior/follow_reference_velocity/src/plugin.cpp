#include <atomic>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <follow_reference_behavior/follow_reference_base.hpp>
#include <as2_motion_reference_handlers/speed_motion.hpp>
#include <as2_motion_reference_handlers/hover_motion.hpp>
#include <as2_core/names/topics.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "uav_follow_reference_velocity/stream_session.hpp"
#include "uav_follow_reference_velocity/stamped_inbox.hpp"
#include "uav_follow_reference_velocity/msg/velocity_frame.hpp"
#include "uav_follow_reference_velocity/msg/velocity_session.hpp"
#include "uav_follow_reference_velocity/msg/lease_state.hpp"
#include "uav_follow_reference_velocity/msg/guarded_reference.hpp"
#include "uav_follow_reference_velocity/srv/execution_lease.hpp"

namespace follow_reference_plugin_external_velocity {
using Gate=uav_follow_reference_velocity::StreamSession;
using Frame=uav_follow_reference_velocity::msg::VelocityFrame;
using Session=uav_follow_reference_velocity::msg::VelocitySession;
using Lease=uav_follow_reference_velocity::srv::ExecutionLease;
using LeaseState=uav_follow_reference_velocity::msg::LeaseState;
using Goal=as2_msgs::action::FollowReference::Goal;
using Status=as2_behavior::ExecutionStatus;
using Mode=as2_msgs::msg::ControlMode;
class SpeedHandler:public as2::motionReferenceHandlers::SpeedMotion {
public:
  explicit SpeedHandler(as2::Node * node,const std::string & ns):SpeedMotion(node,ns) {
    desired_control_mode_.yaw_mode=Mode::YAW_ANGLE;
  }
  bool prepare() {return checkMode();}
};
class Plugin:public follow_reference_base::FollowReferenceBase {
  static double wall() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static double seconds(const builtin_interfaces::msg::Time & stamp) {
    return stamp.sec+stamp.nanosec*1e-9;
  }
  double positive(const std::string & name,double value) {
    value=node_ptr_->getParameter<double>(name,value);
    if (!std::isfinite(value) || value<=0) {throw std::invalid_argument(name+" must be positive");}
    return value;
  }
public:
  void ownInit() override {
    platform_state_=0;localization_flag_=false;
    enabled_=node_ptr_->getParameter<bool>("external_velocity.output_enabled",false);
    cfg_.frame=node_ptr_->getParameter<std::string>("external_velocity.planning_frame",node_ptr_->getEarthFrameId());
    cfg_.command_age=positive("external_velocity.command_age",.15);
    cfg_.observation_age=positive("external_velocity.observation_age",.3);
    cfg_.state_age=positive("external_velocity.state_age",.2);
    cfg_.startup_timeout=positive("external_velocity.startup_timeout",2.0);
    cfg_.max_norm=positive("external_velocity.max_speed",1.0);
    cfg_.max_axes={{cfg_.max_norm,cfg_.max_norm,cfg_.max_norm}};
    cfg_.stop_dwell=positive("external_velocity.stop_dwell",.3);
    cfg_.stop_speed=positive("external_velocity.stop_speed",.1);
    if (node_ptr_->getParameter<bool>("use_actuator_commands",false)) {
      throw std::invalid_argument("external velocity requires the AS2 controller route");
    }
    owner_=node_ptr_->get_fully_qualified_name();
    guarded_pub_=node_ptr_->create_publisher<uav_follow_reference_velocity::msg::GuardedReference>(
      "execution/guarded_reference",rclcpp::SensorDataQoS().keep_last(1));
    group_=node_ptr_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;options.callback_group=group_;
    lease_client_=node_ptr_->create_client<Lease>("execution/lease",rmw_qos_profile_services_default,group_);
    lease_sub_=node_ptr_->create_subscription<LeaseState>("execution/lease_state",
      rclcpp::QoS(1).reliable().transient_local(),[this](LeaseState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);lease_inbox_.push(*msg,seconds(msg->header.stamp),wall());
      },options);
    mode_sub_=node_ptr_->create_subscription<as2_msgs::msg::ControllerInfo>("controller/info",rclcpp::QoS(1),
      [this](as2_msgs::msg::ControllerInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);mode_inbox_.push(*msg,seconds(msg->header.stamp),wall());
      },options);
    platform_sub_=node_ptr_->create_subscription<as2_msgs::msg::PlatformInfo>("platform/info",rclcpp::QoS(1),
      [this](as2_msgs::msg::PlatformInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        platform_inbox_.push(*msg,seconds(msg->header.stamp),wall());
      },options);
    pose_sub_=node_ptr_->create_subscription<geometry_msgs::msg::PoseStamped>("self_localization/pose",
      rclcpp::SensorDataQoS(),[this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        pose_inbox_.push(*msg,seconds(msg->header.stamp),wall());
      },options);
    twist_sub_=node_ptr_->create_subscription<geometry_msgs::msg::TwistStamped>("self_localization/twist",
      rclcpp::SensorDataQoS(),[this](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        twist_inbox_.push(*msg,seconds(msg->header.stamp),wall());
      },options);
    session_pub_=node_ptr_->create_publisher<Session>("external_velocity/session",rclcpp::QoS(1).reliable().transient_local());
    frame_sub_=node_ptr_->create_subscription<Frame>("external_velocity/control",rclcpp::SensorDataQoS().keep_last(1),
      [this](Frame::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        frame_inbox_.push(*msg,seconds(msg->header.stamp),wall());
      });
    timer_=node_ptr_->create_wall_timer(std::chrono::milliseconds(20),[this](){execute();});
  }
  bool own_activate(Goal & goal) override {
    if (!enabled_ || goal_active_ || !session_.lease_token.empty() || !supported(goal)) {
      RCLCPP_WARN(node_ptr_->get_logger(),"Velocity Goal rejected: enabled=%d active=%d lease_held=%d supported=%d",
        enabled_,goal_active_,!session_.lease_token.empty(),supported(goal));return false;
    }
    static std::atomic<uint64_t> serial{0};
    session_=Session{};
    session_.session_id=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+"-"+std::to_string(++serial);
    session_.revision=1;session_.target=goal.target_pose;session_.yaw=goal.yaw.angle;
    session_.max_speed.x=goal.max_speed_x;session_.max_speed.y=goal.max_speed_y;session_.max_speed.z=goal.max_speed_z;
    if (!lease_client_->service_is_ready()) {RCLCPP_WARN(node_ptr_->get_logger(),"Velocity Goal rejected: authority unavailable");return false;}
    auto req=std::make_shared<Lease::Request>();req->operation=Lease::Request::ACQUIRE;
    req->owner=owner_;req->session_id=session_.session_id;
    auto future=lease_client_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(200))!=std::future_status::ready) {
      // A late grant cannot silently become usable. Authority must reclaim unacknowledged grants.
      RCLCPP_WARN(node_ptr_->get_logger(),"Velocity Goal rejected: lease response exceeded 200ms");
      lease_client_->remove_pending_request(future);return false;
    }
    auto result=future.get();
    if (!result->success || result->token.empty() ||
        !std::all_of(result->token.begin(),result->token.end(),[](unsigned char c){return std::isalnum(c) || c=='_';})) {
      RCLCPP_WARN(node_ptr_->get_logger(),"Velocity Goal rejected by authority: %s",result->message.c_str());return false;
    }
    session_.lease_token=result->token;
    std::string lease_namespace=node_ptr_->get_namespace();
    while (!lease_namespace.empty() && lease_namespace.front()=='/') {lease_namespace.erase(0,1);}
    if (!lease_namespace.empty()) {lease_namespace+="/";}
    lease_namespace+="execution/"+session_.lease_token;
    speed_=std::make_unique<SpeedHandler>(node_ptr_,lease_namespace);
    hover_=std::make_unique<as2::motionReferenceHandlers::HoverMotion>(node_ptr_,lease_namespace);
    bounds_=cfg_;
    bounds_.max_axes={{goal.max_speed_x,goal.max_speed_y,goal.max_speed_z}};
    gate_=std::make_unique<Gate>(bounds_);
    session_.header.frame_id=cfg_.frame;session_.header.stamp=node_ptr_->now();
    if (!gate_->start(session_.session_id,session_.revision,node_ptr_->now().seconds(),wall(),true)) {return false;}
    grant_wall_=wall();goal_active_=true;prepared_=false;candidate_=false;hold_accepted_=false;release_pending_=false;
    result_.follow_reference_success=false;publish();return true;
  }
  bool own_modify(Goal &) override {return false;} // Cancel/confirmed stop/new Goal required.
  bool own_deactivate(const std::shared_ptr<std::string> & message) override {
    stop();*message="stream revoked; physical stop is reported by external_velocity/session";return true;
  }
  bool own_pause(const std::shared_ptr<std::string> & message) override {
    stop();*message="stream revoked; cancel paused Action and await confirmed stop before new Goal";return true;
  }
  bool own_resume(const std::shared_ptr<std::string> & message) override {
    *message="REPLAN_REQUIRED";return false;
  }
  void own_execution_end(const Status &) override {stop();}
  Status own_run() override {
    return goal_active_ ? Status::RUNNING : Status::FAILURE;
  }
private:
  void apply_frame(const Frame & msg,double now,double received) {
        if (!gate_ || !goal_active_ || msg.lease_token!=session_.lease_token) {return;}
        Gate::Command cmd;cmd.session=msg.session_id;cmd.revision=msg.revision;cmd.sequence=msg.sequence;
        cmd.frame=msg.header.frame_id;cmd.computed=seconds(msg.header.stamp);
        cmd.observed=seconds(msg.observation_stamp);cmd.safety_valid=msg.safety_valid;
        cmd.velocity={{msg.velocity.x,msg.velocity.y,msg.velocity.z}};
        // A valid candidate can initiate mode negotiation, but is never executed before acknowledgement.
        bool finite=true;long double norm=0;
        for(unsigned i=0;i<3;++i) {finite &= std::isfinite(cmd.velocity[i]) && std::abs(cmd.velocity[i])<=bounds_.max_axes[i];norm+=static_cast<long double>(cmd.velocity[i])*cmd.velocity[i];}
        if (cmd.session==session_.session_id && cmd.revision==session_.revision && cmd.sequence>0 &&
            cmd.frame==cfg_.frame && cmd.safety_valid && finite && norm<=static_cast<long double>(cfg_.max_norm)*cfg_.max_norm &&
            cmd.computed>=seconds(session_.header.stamp) && cmd.computed<=now && now-cmd.computed<=cfg_.command_age &&
            cmd.observed>0 && cmd.observed<=cmd.computed && now-cmd.observed<=cfg_.observation_age) {candidate_=true;}
        if (gate_->accept(cmd,now,received)) {accepted_header_=msg.header;accepted_observation_=msg.observation_stamp;}
  }
  bool supported(const Goal & g) const {
    return g.target_pose.header.frame_id==cfg_.frame &&
      std::isfinite(g.target_pose.point.x) && std::isfinite(g.target_pose.point.y) && std::isfinite(g.target_pose.point.z) &&
      g.yaw.mode==as2_msgs::msg::YawMode::FIXED_YAW && std::isfinite(g.yaw.angle) &&
      std::isfinite(g.max_speed_x) && g.max_speed_x>0 && g.max_speed_x<=cfg_.max_norm &&
      std::isfinite(g.max_speed_y) && g.max_speed_y>0 && g.max_speed_y<=cfg_.max_norm &&
      std::isfinite(g.max_speed_z) && g.max_speed_z>0 && g.max_speed_z<=cfg_.max_norm;
  }
  void stop() {goal_active_=false;if(gate_) {gate_->cancel();publish();}}
  void publish() {
    if (!gate_) {return;}
    session_.active=goal_active_ && (gate_->phase()==Gate::Phase::STARTING || gate_->phase()==Gate::Phase::STREAMING);
    session_.stopped=gate_->phase()==Gate::Phase::STOPPED;session_.phase=static_cast<uint8_t>(gate_->phase());
    session_.reason=gate_->reason();session_pub_->publish(session_);
  }
  void execute() {
    if (!gate_ || session_.lease_token.empty()) {return;}
    double now=0,steady=0,pending_frame_wall=0;Frame pending_frame;bool has_frame=false;
    Gate::Evidence e;
    bool speed_allowed=false;
    {std::lock_guard<std::mutex> lock(mutex_);
      now=node_ptr_->now().seconds();steady=wall();
      if (inbox_ros_>0 && now<inbox_ros_) {
        pose_inbox_.clear();twist_inbox_.clear();platform_inbox_.clear();
        mode_inbox_.clear();lease_inbox_.clear();frame_inbox_.clear();
      }
      inbox_ros_=now;
      const auto * pose=pose_inbox_.select(now,steady,cfg_.state_age);
      pose_stamp_=0;pose_wall_=0;
      if (pose) {
        const auto & p=pose->value.pose.position;const auto & q=pose->value.pose.orientation;
        const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
        if (pose->value.header.frame_id==cfg_.frame && std::isfinite(p.x) && std::isfinite(p.y) &&
            std::isfinite(p.z) && std::isfinite(norm) && std::abs(norm-1)<1e-3) {
          pose_stamp_=pose->stamp;pose_wall_=pose->received;
        }
      }
      const auto * twist=twist_inbox_.select(now,steady,cfg_.state_age);
      twist_stamp_=twist?twist->stamp:0;actual_speed_=0;
      if (twist) {const auto & v=twist->value.twist.linear;actual_speed_=std::hypot(std::hypot(v.x,v.y),v.z);}
      const auto * platform=platform_inbox_.select(now,steady,cfg_.state_age);
      platform_stamp_=platform?platform->stamp:0;
      platform_flying_=platform && platform->value.status.state==as2_msgs::msg::PlatformStatus::FLYING;
      const auto * mode=mode_inbox_.select(now,steady,cfg_.state_age);
      mode_=mode?mode->value:as2_msgs::msg::ControllerInfo{};mode_wall_=mode?mode->received:0;
      const auto * lease=lease_inbox_.select(now,steady,cfg_.state_age);
      lease_state_=lease?lease->value:LeaseState{};lease_wall_=lease?lease->received:0;
      const auto * frame=frame_inbox_.select(now,steady,cfg_.command_age);
      if (frame) {pending_frame=frame->value;pending_frame_wall=frame->received;has_frame=true;}
      e.pose_stamp=steady-pose_wall_<=cfg_.state_age?pose_stamp_:0;
      e.twist_stamp=twist_stamp_;e.platform_stamp=platform_stamp_;e.flying=platform_flying_;e.actual_speed=actual_speed_;
      const bool lease_fresh=seconds(lease_state_.header.stamp)>0 && seconds(lease_state_.header.stamp)<=now &&
        now-seconds(lease_state_.header.stamp)<=cfg_.state_age && steady-lease_wall_<=cfg_.state_age;
      e.owns_motion=lease_fresh && lease_state_.owner==owner_ && lease_state_.session_id==session_.session_id &&
        lease_state_.token==session_.lease_token && lease_state_.hold_allowed;
      speed_allowed=lease_state_.speed_allowed;
      e.mode_stamp=seconds(mode_.header.stamp);
      if (steady-mode_wall_>cfg_.state_age) {e.mode_stamp=0;}
      e.speed_mode=mode_.input_control_mode.control_mode==Mode::SPEED && mode_.input_control_mode.yaw_mode==Mode::YAW_ANGLE;
      e.hold_mode=(hold_accepted_ || !e.owns_motion) && (mode_.input_control_mode.control_mode==Mode::HOVER || mode_.input_control_mode.control_mode==Mode::POSITION);
    }
    if (has_frame) {apply_frame(pending_frame,now,pending_frame_wall);}
    if (!e.owns_motion && gate_->phase()==Gate::Phase::STARTING && steady-grant_wall_<=cfg_.state_age) {return;}
    if (e.owns_motion && !speed_allowed) {gate_->cancel();}
    // Only negotiate after an actual policy candidate, state, and authority heartbeat exist.
    const auto fresh_state=[&](double stamp) {return stamp>0 && stamp<=now && now-stamp<=cfg_.state_age;};
    if (goal_active_ && candidate_ && !prepared_ && e.owns_motion && speed_allowed && e.flying &&
        fresh_state(e.pose_stamp) && fresh_state(e.twist_stamp) && fresh_state(e.platform_stamp)) {
      prepared_=speed_->prepare();
      if (!prepared_) {stop();}
      return;
    }
    const auto previous_phase=gate_->phase();
    const auto * previous_command=gate_->command();
    const auto last_command=previous_command ? *previous_command : Gate::Command{};
    const double arrival_gap=steady-gate_->last_accept_wall();
    const auto output=gate_->tick(now,steady,e);
    if (gate_->phase()==Gate::Phase::STOPPING && previous_phase!=Gate::Phase::STOPPING) {
      RCLCPP_WARN(node_ptr_->get_logger(),"Velocity revoked: %s; pose_age=%.3f twist_age=%.3f platform_age=%.3f mode_age=%.3f owns=%d ros_now=%.9f last_sequence=%llu computed_age=%.3f observation_age=%.3f arrival_gap=%.3f",
        gate_->reason().c_str(),now-e.pose_stamp,now-e.twist_stamp,now-e.platform_stamp,now-e.mode_stamp,e.owns_motion,now,(unsigned long long)last_command.sequence,now-last_command.computed,now-last_command.observed,arrival_gap);
    }
    if (gate_->phase()==Gate::Phase::STOPPING) {goal_active_=false;}
    if (output==Gate::Output::SPEED && prepared_ && speed_allowed) {
      const auto * command=gate_->command();if (!command) {return;}
      geometry_msgs::msg::TwistStamped twist;twist.header=accepted_header_;
      twist.twist.linear.x=command->velocity[0];twist.twist.linear.y=command->velocity[1];twist.twist.linear.z=command->velocity[2];
      geometry_msgs::msg::PoseStamped pose;pose.header=twist.header;
      tf2::Quaternion q;q.setRPY(0,0,session_.yaw);pose.pose.orientation=tf2::toMsg(q);
      // SpeedMotion is used for explicit mode negotiation above. Its send method
      // can renegotiate/block against a second cached mode, making a validated
      // sample stale during the send. Publish here only after real feedback and
      // the nonblocking execution gate; this is inside Behavior, never Planner.
      uav_follow_reference_velocity::msg::GuardedReference guarded;
      guarded.owner=owner_;guarded.session_id=session_.session_id;guarded.token=session_.lease_token;
      guarded.sequence=command->sequence;guarded.observation_stamp=accepted_observation_;
      guarded.safety_valid=command->safety_valid;guarded.pose=pose;guarded.twist=twist;
      guarded_pub_->publish(guarded);
    } else if (output==Gate::Output::HOLD && gate_->phase()==Gate::Phase::STOPPING) {
      goal_active_=false;hold_accepted_=hover_->sendHover();
    } else if (output==Gate::Output::STOPPED && !release_pending_) {
      goal_active_=false;release_pending_=true;publish();
      auto req=std::make_shared<Lease::Request>();req->operation=Lease::Request::RELEASE;
      req->owner=owner_;req->session_id=session_.session_id;req->token=session_.lease_token;
      lease_client_->async_send_request(req,[this](rclcpp::Client<Lease>::SharedFuture reply) {
        // Default-group timer owns session mutation; callback only stores the result.
        release_result_=reply.get()->success ? 1 : 2;
      });
    }
    const int release_result=release_result_.exchange(0);
    if (release_result==1) {session_.lease_token.clear();}
    else if (release_result==2) {release_pending_=false;}
    publish();
  }
  uav_follow_reference_velocity::StampedInbox<geometry_msgs::msg::PoseStamped> pose_inbox_;
  uav_follow_reference_velocity::StampedInbox<geometry_msgs::msg::TwistStamped> twist_inbox_;
  uav_follow_reference_velocity::StampedInbox<as2_msgs::msg::PlatformInfo> platform_inbox_;
  uav_follow_reference_velocity::StampedInbox<as2_msgs::msg::ControllerInfo> mode_inbox_;
  uav_follow_reference_velocity::StampedInbox<LeaseState> lease_inbox_;
  uav_follow_reference_velocity::StampedInbox<Frame> frame_inbox_;
  double inbox_ros_=0;
  Gate::Config cfg_,bounds_;
  std::unique_ptr<Gate> gate_;
  std::unique_ptr<SpeedHandler> speed_;
  std::unique_ptr<as2::motionReferenceHandlers::HoverMotion> hover_;
  Session session_;
  std_msgs::msg::Header accepted_header_;
  builtin_interfaces::msg::Time accepted_observation_;
  std::string owner_;
  bool enabled_=false,goal_active_=false,prepared_=false,candidate_=false,hold_accepted_=false,release_pending_=false;
  bool platform_flying_=false;
  std::atomic<int> release_result_{0};
  double pose_stamp_=0,pose_wall_=0,twist_stamp_=0,platform_stamp_=0,actual_speed_=0,lease_wall_=0,mode_wall_=0,grant_wall_=0;
  std::mutex mutex_;LeaseState lease_state_;as2_msgs::msg::ControllerInfo mode_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Client<Lease>::SharedPtr lease_client_;
  rclcpp::Subscription<LeaseState>::SharedPtr lease_sub_;
  rclcpp::Subscription<as2_msgs::msg::ControllerInfo>::SharedPtr mode_sub_;
  rclcpp::Subscription<as2_msgs::msg::PlatformInfo>::SharedPtr platform_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<Frame>::SharedPtr frame_sub_;
  rclcpp::Publisher<Session>::SharedPtr session_pub_;
  rclcpp::Publisher<uav_follow_reference_velocity::msg::GuardedReference>::SharedPtr guarded_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
PLUGINLIB_EXPORT_CLASS(follow_reference_plugin_external_velocity::Plugin,follow_reference_base::FollowReferenceBase)
