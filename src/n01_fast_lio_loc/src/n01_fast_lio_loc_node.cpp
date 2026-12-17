#include "n01_fast_lio_loc/bbs3d_global.hpp"
#include "n01_fast_lio_loc/multi_hypothesis.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <unordered_set>

using namespace std::chrono_literals;
namespace n01_fast_lio_loc {
namespace {
using PointVector = VoxelGaussianMap::PointVector;
double seconds(const builtin_interfaces::msg::Time &t) { return t.sec + 1e-9 * t.nanosec; }
Eigen::Isometry3d poseMatrix(const geometry_msgs::msg::Pose &p) {
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
  Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
  if(q.norm()>.5)t.linear()=q.normalized().toRotationMatrix();
  t.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);return t;
}
geometry_msgs::msg::Pose poseMsg(const Eigen::Isometry3d&t) {
  geometry_msgs::msg::Pose p;p.position.x=t.translation().x();p.position.y=t.translation().y();p.position.z=t.translation().z();
  Eigen::Quaterniond q(t.linear());q.normalize();p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();p.orientation.w=q.w();return p;
}
double tiltDeg(const Eigen::Isometry3d&t){return std::acos(std::clamp(t.linear().col(2).dot(Eigen::Vector3d::UnitZ()),-1.,1.))*180./M_PI;}
PointVector gravityLevel(const PointVector &pts_imu, const Eigen::Matrix3d &R_g) {
  PointVector out; out.reserve(pts_imu.size());
  for (const auto &p : pts_imu) out.push_back(R_g * p);
  return out;
}
uint64_t voxelKey(const Eigen::Vector3d&p,double s){return static_cast<uint64_t>(VoxelGaussianMap::pack(int(std::floor(p.x()/s)),int(std::floor(p.y()/s)),int(std::floor(p.z()/s))));}
}

class FastLioLocNode final : public rclcpp::Node {
 public:
  FastLioLocNode():Node("n01_fast_lio_relocalizer") {
    map_path_=declare_parameter("map_file_path",std::string("/home/demo/lyy/slam_data/maps/mapping_lite_20261109_140536_087.pcd"));
    map_frame_=declare_parameter("map_frame",std::string("map"));fastlio_frame_=declare_parameter("fastlio_map_frame",std::string("n01_fast_lio_map"));
    base_frame_=declare_parameter("base_frame",std::string("base_link"));imu_frame_=declare_parameter("imu_frame",std::string("imu_link"));
    cloud_topic_=declare_parameter("cloud_topic",std::string("/n01/fast_lio/cloud_registered_body"));odom_topic_=declare_parameter("odom_topic",std::string("/n01/fast_lio/odometry"));
    wheel_topic_=declare_parameter("wheel_odom_topic",std::string("/odom"));initial_topic_=declare_parameter("initialpose_topic",std::string("/initialpose"));
    alignment_topic_=declare_parameter("alignment_topic",std::string("/n01/fast_lio/map_alignment"));status_topic_=declare_parameter("status_topic",std::string("/n01/fast_lio/relocalization_status"));
    reference_topic_=declare_parameter("reference_map_topic",std::string("/n01/fast_lio/reference_map"));icp_period_=declare_parameter("icp_period_s",.2);
    auto_relocalize_=declare_parameter("auto_relocalize",true);last_pose_path_=declare_parameter("last_known_pose_path",std::string("/home/demo/lyy/n01_runtime/last_known_pose.json"));
    global_period_=declare_parameter("global_search_period_s",2.0);wheel_aid_=declare_parameter("wheel_aid_enabled",true);
    alignment_pub_=create_publisher<geometry_msgs::msg::PoseStamped>(alignment_topic_,10);
    status_pub_=create_publisher<std_msgs::msg::String>(status_topic_,10);
    reference_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(reference_topic_,rclcpp::QoS(1).reliable().transient_local());
    map_loaded_=map_.load(map_path_,&load_error_);
    if(map_loaded_){rays_=std::make_unique<OccupancyRayChecker>(map_);bbs_=std::make_unique<BBS3DGlobal>(map_,*rays_);mht_=std::make_unique<MultiHypothesisTracker>(map_,*rays_);publishReference();}
    else RCLCPP_ERROR(get_logger(),"cannot load map: %s",load_error_.c_str());
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>(odom_topic_,rclcpp::QoS(10),std::bind(&FastLioLocNode::odomCb,this,std::placeholders::_1));
    wheel_sub_=create_subscription<nav_msgs::msg::Odometry>(wheel_topic_,rclcpp::QoS(50),std::bind(&FastLioLocNode::wheelCb,this,std::placeholders::_1));
    cloud_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(cloud_topic_,rclcpp::QoS(10),std::bind(&FastLioLocNode::cloudCb,this,std::placeholders::_1));
    initial_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(initial_topic_,10,std::bind(&FastLioLocNode::initialCb,this,std::placeholders::_1));
    timer_=create_wall_timer(50ms,std::bind(&FastLioLocNode::tick,this));
    status(map_loaded_?"WAITING_CLOUD":"WAITING_MAP_OR_INITIALPOSE",load_error_);
  }
 private:
  using PointVector=VoxelGaussianMap::PointVector;
  struct OdomSample{double stamp,yaw_rate;Eigen::Isometry3d pose;};
  struct WheelSample{double stamp,vx,vy,wz;};
  struct CloudSample{double stamp{0};PointVector points;};

  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg){
    std::lock_guard<std::mutex> l(mu_);
    const double s = seconds(msg->header.stamp);
    const auto pose = poseMatrix(msg->pose.pose);
    double rate = msg->twist.twist.angular.z;
    if (!(std::abs(rate) > 1e-6)) {
      rate = 0.0;
      if (!odom_.empty()) {
        const auto &prev = odom_.back();
        const double dt = s - prev.stamp;
        if (dt >= 0.01 && dt <= 0.5)
          rate = wrapAngle(Pose4D::fromIsometry(pose).yaw - Pose4D::fromIsometry(prev.pose).yaw) / dt;
      }
    }
    odom_.push_back({s,rate,pose});
    while (!odom_.empty() && s-odom_.front().stamp > 4) odom_.pop_front();
  }
  double maxRecentWheelYawRate(double stamp) {
    std::lock_guard<std::mutex> l(mu_);
    double peak = 0.0;
    for (const auto &w : wheel_)
      if (std::abs(w.stamp - stamp) <= 0.25) peak = std::max(peak, std::abs(w.wz));
    return peak;
  }
  void wheelCb(const nav_msgs::msg::Odometry::SharedPtr msg){
    // Safety contract: wheel odometry contributes twist only. NEVER read msg->pose, ONLY msg->twist.twist!
    const auto&t=msg->twist.twist;std::lock_guard<std::mutex>l(mu_);const double s=seconds(msg->header.stamp);
    wheel_.push_back({s,t.linear.x,t.linear.y,t.angular.z});while(!wheel_.empty()&&s-wheel_.front().stamp>5)wheel_.pop_front();
  }
  void cloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg){PointVector p;std::string e;if(!decodeXYZ(*msg,p,e)){status("WAITING_CLOUD_POINTS",e);return;}std::lock_guard<std::mutex>l(mu_);cloud_={seconds(msg->header.stamp),std::move(p)};}
  void initialCb(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg){
    if(msg->header.frame_id!="/"+map_frame_&&msg->header.frame_id!=map_frame_){status("ICP_REJECTED","initialpose frame mismatch");return;}
    OdomSample od;CloudSample cl;if(!snapshot(cl,od)){status("ICP_REJECTED","initialpose needs synchronized cloud and FAST-LIO odometry");return;}
    const PointVector pts_grav=gravityLevel(cl.points,od.pose.linear());
    has_initial_=true;const Pose4D prior=Pose4D::fromIsometry(poseMatrix(msg->pose.pose));auto g=bbs_->searchLocal(pts_grav,prior,3.5,35.*M_PI/180.);
    if(g.status==GlobalStatus::LOCKED&&!g.hypotheses.empty()&&g.hypotheses[0].metrics.ok)lock(g.hypotheses[0].pose.isometry(),od,"ICP_OK",g.hypotheses[0].metrics);
    else {if(!g.hypotheses.empty())metrics_=g.hypotheses[0].metrics;status("ICP_REJECTED",g.hypotheses.empty()?"local search found no hypothesis":g.hypotheses[0].metrics.reason);}
  }
  bool decodeXYZ(const sensor_msgs::msg::PointCloud2&m,PointVector&out,std::string&err){
    const sensor_msgs::msg::PointField *fx=nullptr,*fy=nullptr,*fz=nullptr;for(const auto&f:m.fields){if(f.name=="x")fx=&f;else if(f.name=="y")fy=&f;else if(f.name=="z")fz=&f;}
    if(!fx||!fy||!fz){err="PointCloud2 missing x/y/z";return false;}auto size=[](uint8_t d){return d==sensor_msgs::msg::PointField::FLOAT32?4u:d==sensor_msgs::msg::PointField::FLOAT64?8u:0u;};
    if(!size(fx->datatype)||!size(fy->datatype)||!size(fz->datatype)){err="PointCloud2 XYZ must be float32/float64";return false;}
    const size_t count=size_t(m.width)*m.height;out.reserve(std::min<size_t>(count,120000));const size_t stride=std::max<size_t>(1,(count+119999)/120000);
    auto value=[&](const uint8_t*p,const sensor_msgs::msg::PointField*f){if(f->datatype==sensor_msgs::msg::PointField::FLOAT32){float v;std::memcpy(&v,p+f->offset,4);return double(v);}double v;std::memcpy(&v,p+f->offset,8);return v;};
    for(size_t i=0;i<count;i+=stride){const size_t row=i/m.width,col=i%m.width,off=row*m.row_step+col*m.point_step;if(off+m.point_step>m.data.size())break;const uint8_t*p=m.data.data()+off;Eigen::Vector3d q(value(p,fx),value(p,fy),value(p,fz));if(q.allFinite())out.push_back(q);}if(out.size()<20){err="too few finite cloud points";return false;}return true;
  }
  bool snapshot(CloudSample&c,OdomSample&o){std::lock_guard<std::mutex>l(mu_);if(cloud_.points.empty()||odom_.empty())return false;c=cloud_;return interpolateOdom(c.stamp,o);}
  bool interpolateOdom(double stamp,OdomSample&out){if(odom_.empty())return false;auto best=std::min_element(odom_.begin(),odom_.end(),[&](auto&a,auto&b){return std::abs(a.stamp-stamp)<std::abs(b.stamp-stamp);});if(std::abs(best->stamp-stamp)>.15)return false;auto hi=std::lower_bound(odom_.begin(),odom_.end(),stamp,[](auto&a,double s){return a.stamp<s;});if(hi==odom_.begin()||hi==odom_.end()){out=*best;return true;}auto lo=std::prev(hi);const double u=(stamp-lo->stamp)/(hi->stamp-lo->stamp);out.stamp=stamp;out.yaw_rate=(1-u)*lo->yaw_rate+u*hi->yaw_rate;out.pose=Eigen::Isometry3d::Identity();out.pose.translation()=(1-u)*lo->pose.translation()+u*hi->pose.translation();Eigen::Quaterniond qa(lo->pose.linear()),qb(hi->pose.linear());out.pose.linear()=qa.slerp(u,qb).normalized().toRotationMatrix();return true;}
  bool stationary(double stamp){std::lock_guard<std::mutex>l(mu_);if(wheel_.empty()||std::abs(wheel_.back().stamp-stamp)>.2)return false;int n=0;for(auto it=wheel_.rbegin();it!=wheel_.rend()&&stamp-it->stamp<=.35;++it){if(std::hypot(it->vx,it->vy)>.025||std::abs(it->wz)>.035)return false;++n;}return n>=3;}
  void tick(){
    const double now=this->now().seconds();if(now-last_tick_<icp_period_)return;last_tick_=now;CloudSample cl;OdomSample od;if(!map_loaded_){status("WAITING_MAP_OR_INITIALPOSE",load_error_);return;}if(!snapshot(cl,od)){status("ICP_SKIP_ODOM_TIME","no odom within 0.15s of cloud");return;}
    const PointVector pts_grav=gravityLevel(cl.points,od.pose.linear());
    if(!valid_){autoRelocalize(cl,od,now);return;}
    if (std::abs(od.yaw_rate) > 0.25 || (wheel_aid_ && maxRecentWheelYawRate(cl.stamp) > 0.25)) {
      publishAlignment();
      status("ICP_SKIP_ROTATING","FAST-LIO or wheel yaw rate exceeds 0.25 rad/s");
      return;
    }
    if (wheel_aid_ && stationary(cl.stamp)) {
      last_icp_ok_s_ = now;
      publishAlignment();
      status("ICP_SKIP_ZUPT","wheel twist stationary; keeping valid alignment");
      return;
    }
    Eigen::Isometry3d predicted_grav=T_map_fastlio_*Eigen::Translation3d(od.pose.translation());auto a=map_.align(pts_grav,predicted_grav,false,false,/*tracking_mode=*/true);Pose4D pp=Pose4D::fromIsometry(predicted_grav),np=Pose4D::fromIsometry(a.first);const double jump=std::hypot(np.x-pp.x,np.y-pp.y),dyaw=std::abs(wrapAngle(np.yaw-pp.yaw));
    if(jump>.6||dyaw>15*M_PI/180.){publishAlignment();status("ICP_JUMP_REJECTED","correction exceeds 0.6m/15deg");return;}if(tiltDeg(T_map_fastlio_)>10.){publishAlignment();status("ICP_VERIFY_REJECTED","map alignment tilt exceeds 10deg");return;}
    if(a.second.degeneracy_ratio<.04){Eigen::Vector2d d(np.x-pp.x,np.y-pp.y),axis=a.second.degenerate_axis;d-=axis*axis.dot(d);np.x=pp.x+d.x();np.y=pp.y+d.y();a.first=np.isometry();a.second=map_.evaluateContinuous(pts_grav,a.first,/*tracking_mode=*/true);}
    PointVector world;world.reserve(pts_grav.size());for(const auto&p:pts_grav)world.push_back(a.first*p);a.second.ray_penetration_ratio=rays_->checkRays(a.first.translation(),world);
    const double ray_limit = (a.second.inlier_ratio >= 0.80 && a.second.struct_inlier_ratio >= 0.85) ? 0.35 : 0.25;
    if (!(a.second.ray_penetration_ratio <= ray_limit)) {
      a.second.ok = false;
      a.second.reason = "ray penetration exceeds tracking limit";
    }
    if(!a.second.ok){metrics_=a.second;publishAlignment();status("ICP_VERIFY_REJECTED",a.second.reason);return;}
    const double alpha = a.second.inlier_ratio >= 0.65 ? 0.25 : 0.12;
    Pose4D sm{pp.x+alpha*(np.x-pp.x),pp.y+alpha*(np.y-pp.y),pp.z,wrapAngle(pp.yaw+alpha*wrapAngle(np.yaw-pp.yaw))};lock(sm.isometry(),od,"ICP_OK",a.second);
  }
  void autoRelocalize(const CloudSample&cl,const OdomSample&od,double now){
    const PointVector pts_grav=gravityLevel(cl.points,od.pose.linear());
    if(!auto_relocalize_){status("WAITING_MAP_OR_INITIALPOSE","auto_relocalize=false");return;}if(now-last_global_<global_period_&&priors_tried_)return;
    if(mht_active_&&std::hypot(od.pose.translation().x()-mht_origin_.x(),od.pose.translation().y()-mht_origin_.y())>=.4){Eigen::Isometry3d T_rel_grav=Eigen::Isometry3d::Identity();T_rel_grav.translation()=od.pose.translation()-mht_last_odom_.translation();mht_->update(T_rel_grav,pts_grav);mht_last_odom_=od.pose;if(mht_->locked()){const auto&h=mht_->hypotheses()[0];lock(h.pose.isometry(),od,"AUTO_MHT_OK",h.metrics);mht_active_=false;return;}status("AMBIGUOUS","multi-hypothesis tracking");return;}
    last_global_=now;if(!priors_tried_){priors_tried_=true;std::vector<std::pair<std::string,Pose4D>> priors;Pose4D saved;if(readLast(saved))priors.push_back({"last_known_pose",saved});priors.push_back({"map_origin",Pose4D{0,0,map_.localFloorZ(0,0)-map_.scanFloorZ(pts_grav),0}});for(const auto&p:priors){auto r=bbs_->searchLocal(pts_grav,p.second,1.5,.65);if(r.status==GlobalStatus::LOCKED&&!r.hypotheses.empty()){lock(r.hypotheses[0].pose.isometry(),od,"AUTO_PRIOR_OK",r.hypotheses[0].metrics);return;}}}
    auto g=bbs_->searchGlobal(pts_grav);if(g.status==GlobalStatus::LOCKED&&!g.hypotheses.empty()){lock(g.hypotheses[0].pose.isometry(),od,"AUTO_GLOBAL_OK",g.hypotheses[0].metrics);return;}if(g.status==GlobalStatus::AMBIGUOUS){mht_->initialize(g.hypotheses);mht_active_=true;mht_origin_=od.pose.translation();mht_last_odom_=od.pose;}status(toString(g.status),g.hypotheses.empty()?"global search found no hypothesis":g.hypotheses[0].metrics.reason);
  }
  void lock(const Eigen::Isometry3d&T_map_grav,const OdomSample&od,const std::string&state,const AlignmentMetrics&m){T_map_fastlio_=T_map_grav*Eigen::Translation3d(-od.pose.translation());metrics_=m;valid_=true;last_icp_ok_s_=this->now().seconds();has_initial_=true;publishAlignment();saveLast(Pose4D::fromIsometry(T_map_grav));status(state,m.reason);}
  void publishAlignment(){if(!valid_)return;geometry_msgs::msg::PoseStamped m;m.header.stamp=now();m.header.frame_id=map_frame_;m.pose=poseMsg(T_map_fastlio_);alignment_pub_->publish(m);}
  void status(std::string state,const std::string&reason){
    const double now = this->now().seconds();
    const double icp_stale_s = valid_ && last_icp_ok_s_ > 0 ? std::max(0.0, now - last_icp_ok_s_) : 0.0;
    if (icp_stale_s > 15.0 && (state == "ICP_JUMP_REJECTED" || state == "ICP_VERIFY_REJECTED"))
      state = "ICP_STALE_DEGRADED";
    std::ostringstream s;s<<std::fixed<<std::setprecision(4)<<"{\"state\":\""<<state<<"\",\"reason\":\"";for(char c:reason)s<<(c=='\"'?' ':c);s<<"\",\"map_file_path\":\""<<map_path_<<"\",\"map_loaded\":"<<(map_loaded_?"true":"false")<<",\"has_initialpose\":"<<(has_initial_?"true":"false")<<",\"valid\":"<<(valid_?"true":"false")<<",\"icp_stale_s\":"<<icp_stale_s<<",\"fitness\":"<<metrics_.inlier_ratio<<",\"tight_fitness\":"<<metrics_.inlier_ratio<<",\"inlier_rmse\":"<<(std::isfinite(metrics_.surface_rmse_m)?std::to_string(metrics_.surface_rmse_m):"null")<<",\"struct_fitness\":"<<metrics_.struct_inlier_ratio<<",\"ray_penetration\":"<<metrics_.ray_penetration_ratio<<",\"hypotheses\":"<<(mht_active_?mht_->hypotheses().size():0)<<"}";std_msgs::msg::String msg;msg.data=s.str();status_pub_->publish(msg);}
  bool readLast(Pose4D&p){std::ifstream f(last_pose_path_);if(!f)return false;std::ostringstream ss;ss<<f.rdbuf();const std::string x=ss.str();const size_t at=x.find('"'+map_path_+'"');if(at==std::string::npos)return false;const std::string v=x.substr(at);auto get=[&](const char*k,double&o){std::smatch m;std::regex r(std::string("\\\"")+k+"\\\"\\s*:\\s*([-+0-9.eE]+)");if(!std::regex_search(v,m,r))return false;o=std::stod(m[1]);return true;};return get("x",p.x)&&get("y",p.y)&&get("yaw",p.yaw)&&(p.z=map_.localFloorZ(p.x,p.y),true);}
  void saveLast(const Pose4D&p){try{std::filesystem::path path(last_pose_path_);if(path.has_parent_path())std::filesystem::create_directories(path.parent_path());std::filesystem::path temp=path;temp+=".tmp";{std::ofstream f(temp,std::ios::trunc);if(!f)return;f<<"{\n  \""<<map_path_<<"\": {\"x\": "<<p.x<<", \"y\": "<<p.y<<", \"yaw\": "<<p.yaw<<"}\n}\n";f.flush();if(!f)return;}std::filesystem::rename(temp,path);}catch(...) {}}
  void publishReference(){sensor_msgs::msg::PointCloud2 m;m.header.frame_id=map_frame_;m.height=1;m.is_bigendian=false;m.is_dense=true;m.point_step=12;m.fields.resize(3);const char*n[3]={"x","y","z"};for(int i=0;i<3;++i){m.fields[i].name=n[i];m.fields[i].offset=i*4;m.fields[i].datatype=sensor_msgs::msg::PointField::FLOAT32;m.fields[i].count=1;}std::unordered_set<uint64_t>seen;std::vector<Eigen::Vector3f>pts;for(const auto&p:map_.rawPoints())if(seen.insert(voxelKey(p,.2)).second)pts.push_back(p.cast<float>());m.width=pts.size();m.row_step=m.point_step*m.width;m.data.resize(m.row_step);std::memcpy(m.data.data(),pts.data(),m.data.size());reference_pub_->publish(m);}

  std::string map_path_,map_frame_,fastlio_frame_,base_frame_,imu_frame_,cloud_topic_,odom_topic_,wheel_topic_,initial_topic_,alignment_topic_,status_topic_,reference_topic_,last_pose_path_,load_error_;
  double last_icp_ok_s_ = 0.0;
  double icp_period_{.2},global_period_{2},last_tick_{0},last_global_{0};bool auto_relocalize_{true},wheel_aid_{true},map_loaded_{false},has_initial_{false},valid_{false},priors_tried_{false},mht_active_{false};
  VoxelGaussianMap map_;std::unique_ptr<OccupancyRayChecker>rays_;std::unique_ptr<BBS3DGlobal>bbs_;std::unique_ptr<MultiHypothesisTracker>mht_;AlignmentMetrics metrics_;Eigen::Isometry3d T_map_fastlio_{Eigen::Isometry3d::Identity()},mht_last_odom_{Eigen::Isometry3d::Identity()};Eigen::Vector3d mht_origin_{Eigen::Vector3d::Zero()};
  std::mutex mu_;std::deque<OdomSample>odom_;std::deque<WheelSample>wheel_;CloudSample cloud_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr alignment_pub_;rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr reference_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_,wheel_sub_;rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace n01_fast_lio_loc

int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<n01_fast_lio_loc::FastLioLocNode>());rclcpp::shutdown();return 0;}
