// Native Humble integration of Avoid-MPC; upstream provenance in LICENSE.
#include "avoid_mpc/planner.hpp"
#include "avoid_mpc/synchronized_state.hpp"
#include "avoid_mpc/task_frame.hpp"
#include <as2_msgs/msg/yaw_mode.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <uav_follow_reference_acro/msg/control_frame.hpp>
#include <uav_follow_reference_acro/msg/control_session.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <atomic>
#include <fstream>
#include <iomanip>
#include <deque>
#include <thread>
using Pose=geometry_msgs::msg::PoseStamped;
using Twist=geometry_msgs::msg::TwistStamped;
using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
using Imu=sensor_msgs::msg::Imu;
using Session=uav_follow_reference_acro::msg::ControlSession;
using Frame=uav_follow_reference_acro::msg::ControlFrame;
namespace {
double stamp(const builtin_interfaces::msg::Time &t){return t.sec+t.nanosec*1e-9;}
template<class V> Eigen::Vector3d vector(const V &v){return {v.x,v.y,v.z};}
Eigen::Quaterniond quat(const geometry_msgs::msg::Quaternion &q){
  Eigen::Quaterniond result(q.w,q.x,q.y,q.z);
  if(!result.coeffs().allFinite() || std::abs(result.norm()-1.)>.01)
    throw std::runtime_error("invalid orientation");
  return result.normalized();
}
Eigen::Matrix4d matrix(const geometry_msgs::msg::Transform &t){
  Eigen::Matrix4d m=Eigen::Matrix4d::Identity();m.topLeftCorner<3,3>()=quat(t.rotation).toRotationMatrix();
  m.topRightCorner<3,1>()=vector(t.translation);return m;
}
Eigen::Matrix4d matrix(const Pose &p){
  Eigen::Matrix4d m=Eigen::Matrix4d::Identity();m.topLeftCorner<3,3>()=quat(p.pose.orientation).toRotationMatrix();
  m.topRightCorner<3,1>()=vector(p.pose.position);return m;
}
template<class T> void append(std::deque<T> &queue,const T &value){
  if(!queue.empty() && stamp(value->header.stamp)<stamp(queue.back()->header.stamp)) queue.clear();
  queue.push_back(value);if(queue.size()>300)queue.pop_front();
}
template<class T> T nearest(const std::deque<T> &queue,double time,double skew,const char *name){
  if(queue.empty())throw std::runtime_error(std::string(name)+": input history empty");
  for(auto it=queue.rbegin();it!=queue.rend();++it) {
    const double age=time-stamp((*it)->header.stamp);
    if(age>=0) {
      if(age>skew)throw std::runtime_error(std::string(name)+": input timestamp skew age="+std::to_string(age));
      return *it;
    }
  }
  throw std::runtime_error(std::string(name)+": waiting for clock to reach buffered input");
}
}
class AvoidNode : public rclcpp::Node {
 public:
  AvoidNode():Node("avoid_mpc"),buffer_(get_clock()),listener_(buffer_) {
    auto timing_path=declare_parameter<std::string>("timing_file", "");
    if(!timing_path.empty()){timing_.open(timing_path);timing_<<"event,wall,ros,source_stamp,aux_stamp\n";timing_<<std::setprecision(17);}
    body_=declare_parameter<std::string>("body_frame","drone0/base_link");
    task_yaw_=declare_parameter("task_frame_yaw",0.);
    task_frame_=avoid_mpc::TaskFrame(task_yaw_);
    camera_=declare_parameter<std::string>("camera","avoid_front");
    imu_topic_=declare_parameter<std::string>("imu_topic","sensor_measurements/imu/data");
    age_=declare_parameter("sensor_timeout",.25);skew_=declare_parameter("pairing_skew",.05);
    solve_age_=declare_parameter("solve_timeout",.10);
    hover_=declare_parameter("hover_throttle",0.);thrust_scale_=declare_parameter("max_thrust_newtons",15.);
    if(!(age_>0 && skew_>0 && solve_age_>0 && thrust_scale_>0))throw std::invalid_argument("invalid time/thrust limits");
    radius_=declare_parameter("collision_radius",.5);clearance_=declare_parameter("waypoint_clearance",.2);
    if(!std::isfinite(radius_)||radius_<=0||!std::isfinite(clearance_)||clearance_<=0)throw std::invalid_argument("invalid collision geometry");
    auto model=ament_index_cpp::get_package_share_directory("uav_avoid_mpc_native")+"/model/avoid_mpc_model.so";
    const double weights[]={50,50,100,100,1,1,1,0,0,0,0,10,50,100,0,1,1,0,1,1,.3,.3,.5,1,1.2};
    const double gain[]={.999999,.999999,.999999,1},tau[]={6.09837416,6.21675029,15.79816293,0},limits[]={5,15,10,10};
    char error[1024]{};solver_=avoid_mpc_create(model.c_str(),weights,gain,tau,radius_,limits,error,sizeof(error));
    if(!solver_)throw std::runtime_error(error);
    const auto task_mode=declare_parameter<std::string>("task_mode","global_goal");
    if(task_mode!="global_goal" && task_mode!="forward")throw std::invalid_argument("unknown original task mode");
    planner_=std::make_unique<avoid_mpc::Planner>(solver_,clearance_,task_mode=="forward");
    const auto diagnostic_path=declare_parameter<std::string>("diagnostic_file", "");
    if(!diagnostic_path.empty()) {
      diagnostic_.open(diagnostic_path);
      if(!diagnostic_ || !avoid_mpc_trace(solver_,(diagnostic_path+".solver.bin").c_str()))
        throw std::runtime_error("cannot open planner diagnostic files");
      diagnostic_<<std::setprecision(17);
      planner_->observer=[this](int iteration,const Eigen::Vector3d &first,double distance,bool attempted,bool found,const Eigen::Vector3d &edge){
        diagnostic_<<"solve,"<<++diagnostic_solve_<<","<<diagnostic_step_<<","<<iteration<<","<<first.transpose()<<","<<distance<<","<<attempted<<","<<found<<","<<edge.transpose()<<"\n";
      };
    }
    auto qos=rclcpp::SensorDataQoS();
    pose_sub_=create_subscription<Pose>("self_localization/pose",qos,[this](Pose::ConstSharedPtr msg){std::lock_guard<std::mutex> l(mutex_);append(poses_,msg);});
    twist_sub_=create_subscription<Twist>("self_localization/twist",qos,[this](Twist::ConstSharedPtr msg){std::lock_guard<std::mutex> l(mutex_);append(twists_,msg);});
    imu_sub_=create_subscription<Imu>(imu_topic_,qos,[this](Imu::ConstSharedPtr msg){std::lock_guard<std::mutex> l(mutex_);append(imus_,msg);});
    image_sub_=create_subscription<Image>("sensor_measurements/"+camera_+"/depth_planar/image",rclcpp::QoS(1).reliable(),[this](Image::ConstSharedPtr msg){std::lock_guard<std::mutex> l(mutex_);trace("image_received",stamp(msg->header.stamp));append(images_,msg);while(images_.size()>5)images_.pop_front();});
    info_sub_=create_subscription<Info>("sensor_measurements/"+camera_+"/depth_planar/camera_info",qos,[this](Info::ConstSharedPtr msg){std::lock_guard<std::mutex> l(mutex_);info_=msg;});
    session_sub_=create_subscription<Session>("external_acro/session",rclcpp::QoS(1).reliable().transient_local(),[this](Session::ConstSharedPtr msg){std::lock_guard<std::mutex> l(mutex_);session_=msg;});
    output_=create_publisher<Frame>("external_acro/control",qos);
    ready_=create_publisher<std_msgs::msg::Bool>("avoid_mpc/ready",1);
    status_=create_publisher<std_msgs::msg::String>("avoid_mpc/status",10);
    parameter_callback_=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &parameters){
      rcl_interfaces::msg::SetParametersResult result;result.successful=true;
      for(const auto &p:parameters) if(p.get_name()=="hover_throttle") {
        if(p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE || !(p.as_double()>.1 && p.as_double()<.85)) {
          result.successful=false;result.reason="hover_throttle must be measured and within (0.1,0.85)";
        }
      }
      if(result.successful)for(const auto &p:parameters)if(p.get_name()=="hover_throttle")hover_=p.as_double();
      return result;
    });
    dispatch_timer_=create_wall_timer(std::chrono::milliseconds(10),[this]{dispatch();});
    worker_=std::thread([this]{run();});
  }
  ~AvoidNode() override {stop_=true;if(worker_.joinable())worker_.join();planner_.reset();avoid_mpc_destroy(solver_);}
 private:
  void health(bool ready,const std::string &status){
    std_msgs::msg::Bool b;b.data=ready;ready_->publish(b);
    std_msgs::msg::String s;s.data=status;status_->publish(s);
  }
  void trace(const char *event,double source=0,double aux=0){
    if(!timing_.is_open())return;
    std::lock_guard<std::mutex> lock(timing_mutex_);
    timing_<<event<<","<<std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()<<","<<now().seconds()<<","<<source<<","<<aux<<"\n";timing_.flush();
  }
  void tick(){
    const double start=now().seconds();
    trace("tick_start",start);
    Pose::ConstSharedPtr pose,depth_pose;Twist::ConstSharedPtr twist;
    Imu::ConstSharedPtr imu;Image::ConstSharedPtr image;Info::ConstSharedPtr info;Session::ConstSharedPtr session;
    Eigen::Vector3d specific=Eigen::Vector3d::Zero();
    {
      std::lock_guard<std::mutex> l(mutex_);
      if(poses_.empty()||images_.empty()||!info_)throw std::runtime_error("waiting for pose/depth/calibration");
      if(!avoid_mpc::synchronized_state(poses_,twists_,imus_,start,age_,skew_,
          [](const auto &message){return stamp(message->header.stamp);},pose,twist,imu))
        throw std::runtime_error("no synchronized state/twist/IMU inside original age/skew budgets");
      image=nearest(images_,start,age_,"depth");info=info_;session=session_;
      depth_pose=nearest(poses_,stamp(image->header.stamp),skew_,"depth_pose");
      // Original center-of-gravity weighted ten-sample filter, at this state's time.
      double total=0;int n=0;
      for(auto it=imus_.rbegin();it!=imus_.rend()&&n<10;++it){
        if(stamp((*it)->header.stamp)>stamp(imu->header.stamp))continue;
        if(stamp(imu->header.stamp)-stamp((*it)->header.stamp)>.15)break;
        if((*it)->header.frame_id!=imu->header.frame_id)throw std::runtime_error("IMU frame changed");
        double weight=std::pow(.8,n++);specific+=weight*vector((*it)->linear_acceleration);total+=weight;
      }
      if(n<2)throw std::runtime_error("insufficient IMU history");specific/=total;
    }
    for(double t:{stamp(pose->header.stamp),stamp(twist->header.stamp),stamp(imu->header.stamp),stamp(image->header.stamp)})
      if(start-t<0 || start-t>age_)throw std::runtime_error("stale or future sensor input");
    if(!(hover_.load()>.1 && hover_.load()<.85))throw std::runtime_error("hover_throttle calibration required");
    if(pose->header.frame_id!="earth" || depth_pose->header.frame_id!="earth")throw std::runtime_error("state must use earth ENU");
    if(info->width!=image->width || info->height!=image->height || info->header.frame_id!=image->header.frame_id ||
       info->k[0]<=0 || info->k[4]<=0 || !std::all_of(info->d.begin(),info->d.end(),[](double x){return x==0;}))
      throw std::runtime_error("camera calibration mismatch");
    auto optical=matrix(buffer_.lookupTransform(body_,image->header.frame_id,tf2::TimePointZero).transform);
    auto imu_rotation=matrix(buffer_.lookupTransform(body_,imu->header.frame_id,tf2::TimePointZero).transform).topLeftCorner<3,3>().eval();
    const auto rotation=(task_frame_.to_task_rotation()*quat(pose->pose.orientation).toRotationMatrix()).eval();
    Eigen::Vector3d velocity=vector(twist->twist.linear);
    if(twist->header.frame_id==body_)velocity=rotation*velocity;
    else if(twist->header.frame_id==pose->header.frame_id)velocity=task_frame_.to_task(velocity);
    else throw std::runtime_error("unknown velocity frame");
    Eigen::Vector3d accel=rotation*imu_rotation*specific-Eigen::Vector3d(0,0,9.81);
    if(!accel.allFinite()||!velocity.allFinite())throw std::runtime_error("non-finite dynamics input");
    if(!map_){
      avoid_mpc::MapConfig c;c.fx=info->k[0];c.fy=info->k[4];c.cx=info->k[2];c.cy=info->k[5];c.Tbc=optical;
      c.pixel2Meter=1.;map_=std::make_unique<FrameKDMap>(c);calibration_=*info;extrinsic_=optical;
    } else if(calibration_.k!=info->k || calibration_.width!=info->width || calibration_.height!=info->height ||
              (extrinsic_-optical).norm()>1e-6)throw std::runtime_error("camera calibration changed; restart required");
    double image_stamp=stamp(image->header.stamp);
    if(image_stamp!=last_image_){
      auto view=cv_bridge::toCvShare(image);
      cv::Mat depth;
      if(image->encoding=="32FC1")depth=view->image;
      else if(image->encoding=="16UC1")view->image.convertTo(depth,CV_32FC1,.001);
      else throw std::runtime_error("expected axial depth in 32FC1 metres or 16UC1 millimetres");
      int valid=0;for(int row=0;row<depth.rows;++row)for(int col=0;col<depth.cols;++col){float d=depth.at<float>(row,col);valid+=std::isfinite(d)&&d>.1&&d<100.;}
      if(valid<depth.rows*depth.cols/10)throw std::runtime_error("insufficient valid depth coverage");
      map_->AddVertex(task_frame_.pose_to_task(matrix(*depth_pose)),depth);map_->UpdateKeyframes();last_image_=image_stamp;
    }
    trace("map_ready",image_stamp,stamp(pose->header.stamp));
    health(true,"inputs_ready");
    if(!session || !session->active)return;
    trace("solve_start",image_stamp,stamp(pose->header.stamp));
    if(session->control_mode!=Frame::ATTITUDE || session->target.header.frame_id!="earth" || (session->yaw.mode!=as2_msgs::msg::YawMode::FIXED_YAW && session->yaw.mode!=as2_msgs::msg::YawMode::YAW_FROM_TOPIC))
      throw std::runtime_error("unsupported control session mode/frame/yaw");
    if(session->yaw.mode==as2_msgs::msg::YawMode::FIXED_YAW &&
       std::abs(std::remainder(session->yaw.angle-task_yaw_,2.*std::acos(-1.)))>1.e-6)
      throw std::runtime_error("baseline supports only task-frame zero fixed yaw");
    std::string key=session->session_id+":"+std::to_string(session->revision);
    if(key!=session_key_){planner_->reset();session_key_=key;}
    Eigen::Vector3d goal=task_frame_.to_task(vector(session->target.point)),bounds=vector(session->max_speed);
    if(!goal.allFinite() || !bounds.allFinite() || (bounds.array()<=0).any() || !std::isfinite(session->yaw.angle))
      throw std::runtime_error("invalid goal or speed bounds");
    // Conservative Euclidean cap preserves all three per-axis session bounds.
    double speed=std::min(10.,bounds.minCoeff());
    const Eigen::Vector3d measured_position=task_frame_.to_task(vector(pose->pose.position));
    Eigen::Vector3d position=measured_position;
    double dt=start-stamp(pose->header.stamp)+.015;
    position+=velocity*dt+.5*accel*dt*dt;velocity+=accel*dt;
    avoid_mpc::State state{};
    std::copy(position.data(),position.data()+3,state.begin());
    state[3]=std::atan2(rotation(1,0),rotation(0,0));
    std::copy(velocity.data(),velocity.data()+3,state.begin()+4);std::copy(accel.data(),accel.data()+3,state.begin()+7);
    std::array<double,4> control{};double residual=0;std::string status;
    if(diagnostic_.is_open()) {
      diagnostic_<<"step,"<<++diagnostic_step_<<","<<start<<","<<pose->header.stamp.sec<<","<<pose->header.stamp.nanosec
        <<","<<twist->header.stamp.sec<<","<<twist->header.stamp.nanosec<<","<<imu->header.stamp.sec<<","<<imu->header.stamp.nanosec
        <<","<<image->header.stamp.sec<<","<<image->header.stamp.nanosec<<","<<depth_pose->header.stamp.sec<<","<<depth_pose->header.stamp.nanosec
        <<","<<measured_position.transpose()<<","<<goal.transpose()<<","<<speed<<"\n";
    }
    const bool solved=planner_->step(*map_,state,goal,0.,speed,control,residual,status,&measured_position);
    if(diagnostic_.is_open())diagnostic_.flush();
    // Diagnostic durations, not sensor or completion stamps. Trace even when
    // the genuine result will be rejected by its original deadline below.
    const auto &profile=planner_->diagnostics();
    trace("planner_solver_seconds",profile.solver_wall_s,profile.step_wall_s);
    trace("planner_total_seconds",profile.step_wall_s);
    if(!solved){
      const auto reason="solver rejected: "+status+" residual="+std::to_string(residual);
      throw std::runtime_error(reason);
    }
    auto completed=now();trace("solve_end",image_stamp,stamp(pose->header.stamp));
    if(completed.seconds()-start>solve_age_ || completed.seconds()-image_stamp>age_ ||
       completed.seconds()-stamp(pose->header.stamp)>age_ || completed.seconds()<start)
      throw std::runtime_error("solve result expired: compute="+std::to_string(completed.seconds()-start)+
        " depth="+std::to_string(completed.seconds()-image_stamp)+
        " state="+std::to_string(completed.seconds()-stamp(pose->header.stamp)));
    Eigen::Vector3d desired(control[0],control[1],control[2]);
    if(!desired.allFinite() || desired.z()<=0)throw std::runtime_error("invalid desired acceleration");
    const double heading_yaw=0.; // Original published yaw, without active observation.
    Eigen::Vector3d z=desired.normalized(),heading(std::cos(heading_yaw),std::sin(heading_yaw),0);
    Eigen::Vector3d y=z.cross(heading).normalized(),x=y.cross(z);Eigen::Matrix3d attitude;
    attitude.col(0)=x;attitude.col(1)=y;attitude.col(2)=z;Eigen::Quaterniond q(task_frame_.to_earth_rotation()*attitude);
    double throttle=hover_.load()*desired.dot(rotation.col(2))/9.81;
    if(!std::isfinite(throttle) || throttle<.1 || throttle>.85)throw std::runtime_error("thrust outside calibrated envelope");
    Frame frame;frame.header.stamp=completed;frame.header.frame_id=body_;frame.last_successful_solve=completed;
    frame.control_mode=Frame::ATTITUDE;frame.attitude_frame_id="earth";frame.solver_ok=true;
    frame.session_id=session->session_id;frame.revision=session->revision;
    frame.attitude.w=q.w();frame.attitude.x=q.x();frame.attitude.y=q.y();frame.attitude.z=q.z();
    frame.thrust_newtons=throttle*thrust_scale_;
    {
      std::lock_guard<std::mutex> l(mutex_);
      if(!session_||!session_->active||session_->session_id!=session->session_id||session_->revision!=session->revision)return;
      // A paused/coarse ROS clock can give two solves one completion stamp.
      // Preserve that real stamp and retain the earlier command; distinct
      // results must not share an identity at the execution boundary.
      if(!pending_.empty() && pending_.back().frame.session_id==frame.session_id &&
         pending_.back().frame.revision==frame.revision &&
         rclcpp::Time(frame.header.stamp)<=rclcpp::Time(pending_.back().frame.header.stamp))return;
      pending_.push_back({frame,image_stamp,stamp(pose->header.stamp)});
      trace("enqueued",completed.seconds(),start);
      while(pending_.size()>8)pending_.pop_front();
    }
    // A completed command should not wait for the next 10ms repetition tick.
    // Use the same locked session/age checks, with its genuine completion stamp.
    dispatch(true);
    std::vector<Eigen::Vector3d> nearest_points;std::vector<double> nearest_distances;
    map_->QueryNearest(position,1,nearest_points,nearest_distances);
    const auto obstacle=nearest_points.empty()?Eigen::Vector3d::Constant(10000.).eval():nearest_points[0];
    const auto &diagnostics=planner_->diagnostics();
    health(true,status+" residual="+std::to_string(residual)+
      " near_body="+std::to_string(map_->GetNearestDistance(position))+
      " near_goal="+std::to_string(map_->GetNearestDistance(goal))+
      " obstacle="+std::to_string(obstacle.x())+","+std::to_string(obstacle.y())+","+std::to_string(obstacle.z())+
      " u="+std::to_string(control[0])+","+std::to_string(control[1])+","+std::to_string(control[2])+
      " ref0_dist="+std::to_string(diagnostics.first_reference_distance)+
      " edge_queries="+std::to_string(diagnostics.edge_queries)+
      " edge_candidates="+std::to_string(diagnostics.edge_candidates)+
      " mpc_solves="+std::to_string(diagnostics.solves)+
      " edge_seed="+std::to_string(diagnostics.last_edge.x())+","+std::to_string(diagnostics.last_edge.y())+","+std::to_string(diagnostics.last_edge.z())+
      " acc="+std::to_string(accel.x())+","+std::to_string(accel.y())+","+std::to_string(accel.z()));
  }
  void dispatch(bool immediate=false){
    std::lock_guard<std::mutex> l(mutex_);
    if(!session_ || !session_->active)return;
    const double time=now().seconds();
    // Repeat the newest genuinely completed solution with its original stamps.
    // The receiver independently rejects future/expired frames. Keep previous
    // solutions available across clock delivery ordering; do not add source delay.
    for(auto it=pending_.rbegin();it!=pending_.rend();++it){
      const double computed=stamp(it->frame.header.stamp);
      if(it->frame.session_id!=session_->session_id || it->frame.revision!=session_->revision)continue;
      if(time-computed<0 || time-computed>solve_age_ ||
         time-it->depth_stamp>age_ || time-it->state_stamp>age_)continue;
      auto frame=it->frame;frame.sequence=++sequence_;output_->publish(frame);
      if(immediate)trace("dispatch_immediate",computed,time);
      if(computed!=last_dispatched_){trace("dispatched",computed,time);last_dispatched_=computed;}
      return;
    }
  }
  void run(){while(!stop_ && rclcpp::ok()){
    auto next=std::chrono::steady_clock::now()+std::chrono::milliseconds(33);
    try{tick();}catch(const std::exception &e){
      planner_->reset();{std::lock_guard<std::mutex> l(mutex_);pending_.clear();}
      health(false,e.what());
    }
    std::this_thread::sleep_until(next);
  }}
  std::ofstream timing_;std::mutex timing_mutex_;
  std::mutex mutex_;std::thread worker_;std::atomic<bool> stop_{false};
  std::deque<Pose::ConstSharedPtr> poses_;std::deque<Twist::ConstSharedPtr> twists_;std::deque<Imu::ConstSharedPtr> imus_;
  std::deque<Image::ConstSharedPtr> images_;Info::ConstSharedPtr info_;Session::ConstSharedPtr session_;
  std::string body_,camera_,imu_topic_,session_key_;double age_,skew_,solve_age_,thrust_scale_,radius_,clearance_,last_image_=-1;std::atomic<double> hover_{0.};
  rclcpp::TimerBase::SharedPtr dispatch_timer_;
  struct Pending {Frame frame;double depth_stamp,state_stamp;};
  double last_dispatched_=-1;
  std::deque<Pending> pending_;
  std::ofstream diagnostic_;uint64_t diagnostic_step_=0,diagnostic_solve_=0;
  uint64_t sequence_=0;void *solver_=nullptr;std::unique_ptr<avoid_mpc::Planner> planner_;std::unique_ptr<FrameKDMap> map_;
  double task_yaw_=0.;avoid_mpc::TaskFrame task_frame_{0.};
  Info calibration_;Eigen::Matrix4d extrinsic_;tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Subscription<Pose>::SharedPtr pose_sub_;rclcpp::Subscription<Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;rclcpp::Subscription<Session>::SharedPtr session_sub_;
  rclcpp::Publisher<Frame>::SharedPtr output_;rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
};
int main(int argc,char **argv){rclcpp::init(argc,argv);try{auto node=std::make_shared<AvoidNode>();rclcpp::spin(node);node.reset();rclcpp::shutdown();return 0;}catch(const std::exception &e){std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 1;}}
