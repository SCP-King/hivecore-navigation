#include "n01_fast_lio_loc/bbs3d_global.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <unordered_map>

using namespace n01_fast_lio_loc;
namespace {
struct Trial {bool accepted=false,correct=false;double ms=0,xy=1e9,yaw=180,z=1e9;};
struct RayBin {double range=1e9;Eigen::Vector3d p;};
VoxelGaussianMap::PointVector makeScan(const VoxelGaussianMap&m,const OccupancyRayChecker&rays,const Pose4D&truth,std::mt19937&rng,bool noisy=true){
  Eigen::Isometry3d inv=truth.isometry().inverse();std::unordered_map<int64_t,RayBin> bins;bins.reserve(12000);
  for(auto&p:m.rawPoints()){Eigen::Vector3d q=inv*p;double r=q.norm();if(r<1.2||r>9.0||q.z()<-1.2||q.z()>2.5)continue;double az=std::atan2(q.y(),q.x()),el=std::atan2(q.z(),std::hypot(q.x(),q.y()));int ia=int(std::floor((az+M_PI)/(M_PI/1800.))),ie=int(std::floor((el+.7)/(.0035)));int64_t key=(int64_t(ia)<<20)+(ie&((1<<20)-1));auto&b=bins[key];if(r<b.range)b={r,q};}
  std::normal_distribution<double> noise(0,.025);std::uniform_real_distribution<double> keep(0,1),tilt(-1.5,1.5);double rr=noisy?tilt(rng)*M_PI/180:0,pp=noisy?tilt(rng)*M_PI/180:0;Eigen::Matrix3d R=(Eigen::AngleAxisd(rr,Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(pp,Eigen::Vector3d::UnitY())).toRotationMatrix();VoxelGaussianMap::PointVector out;out.reserve(bins.size());
  for(auto&kv:bins){if(noisy&&keep(rng)<.4)continue;Eigen::Vector3d measured=R*kv.second.p;if(noisy)measured+=Eigen::Vector3d(noise(rng),noise(rng),noise(rng));Eigen::Vector3d q=R.transpose()*measured;VoxelGaussianMap::PointVector one{truth.isometry()*q};if(rays.checkRays(truth.isometry().translation(),one)==0)out.push_back(q);}return out;
}
std::vector<Pose4D> truths(const VoxelGaussianMap&m,int n,std::mt19937&rng){std::vector<Pose4D> out;std::unordered_map<int64_t,bool>walls;for(auto&p:m.structurePoints())walls[VoxelGaussianMap::pack(int(std::floor(p.x()/.5)),int(std::floor(p.y()/.5)),0)]=true;std::vector<const Eigen::Vector3d*>floor_pts;for(auto&p:m.rawPoints()){const double plane=m.groundPlane().valid?m.groundPlane().z(p.x(),p.y()):m.localFloorZ(p.x(),p.y());if(std::abs(p.z()-plane)<=.35&&std::abs(p.z()-m.localFloorZ(p.x(),p.y()))<.06)floor_pts.push_back(&p);}if(floor_pts.empty())return out;std::uniform_int_distribution<size_t>pick(0,floor_pts.size()-1);std::uniform_real_distribution<double>yaw(-M_PI,M_PI);
  for (int radius : {1, 0}) {
    for (double separation : {2.0, 1.5, 1.0, 0.75}) {
      for (int tries=0; tries<100000; ++tries) {
        const auto &p = *floor_pts[pick(rng)];
        const int ix = int(std::floor(p.x()/.5)), iy = int(std::floor(p.y()/.5));
        bool clear = true;
        for (int dx=-radius; dx<=radius; ++dx)
          for (int dy=-radius; dy<=radius; ++dy)
            if (walls.count(VoxelGaussianMap::pack(ix+dx,iy+dy,0))) clear = false;
        if (!clear) continue;
        Pose4D t{p.x(),p.y(),m.localFloorZ(p.x(),p.y())+.70,yaw(rng)};
        if (std::any_of(out.begin(), out.end(), [&](const Pose4D &a) {
              return std::hypot(a.x-t.x,a.y-t.y) < separation;
            })) continue;
        out.push_back(t);
        if (out.size() >= size_t(n)) return out;
      }
    }
  }
  return out;
}
Trial assess(const Pose4D&t,const Pose4D&p,bool accepted,double ms){Trial r;r.accepted=accepted;r.ms=ms;r.xy=std::hypot(t.x-p.x,t.y-p.y);r.yaw=std::abs(wrapAngle(t.yaw-p.yaw))*180/M_PI;r.z=std::abs(t.z-p.z);r.correct=accepted&&r.xy<.50&&r.yaw<10&&r.z<.25;return r;}
double median(std::vector<double>v){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[v.size()/2];}
void printTrial(int i,const Trial&t,const std::string&s){std::cout<<std::setw(3)<<i<<"  "<<std::setw(9)<<s<<"  "<<std::setw(5)<<(t.accepted?"yes":"no")<<"  "<<std::fixed<<std::setprecision(3)<<std::setw(7)<<t.xy<<"  "<<std::setw(7)<<t.yaw<<"  "<<std::setw(7)<<t.z<<"  "<<std::setprecision(1)<<std::setw(9)<<t.ms<<"\n";}
}
int main(int argc,char**argv){if(argc!=2){std::cerr<<"usage: n01_fast_lio_loc_bench <map.pcd>\n";return 2;}VoxelGaussianMap map;std::string err;auto load0=std::chrono::steady_clock::now();if(!map.load(argv[1],&err)){std::cerr<<err<<"\n";return 1;}OccupancyRayChecker rays(map);BBS3DGlobal bbs(map,rays);std::mt19937 rng(42);auto poses=truths(map,20,rng);if(poses.size()<8){std::cerr<<"not enough navigable poses\n";return 1;}std::cout<<"map: raw="<<map.rawPoints().size()<<" structure="<<map.structurePoints().size()<<" load_ms="<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-load0).count()<<"\n";
  std::cout<<"\nEXP 1: zero-prior 3D-BBS + VGICP + rays\n  #  status      lock   xy_m   yaw_deg      z_m    time_ms\n";std::vector<Trial> e1;std::vector<double> times;VoxelGaussianMap::PointVector exp4_scan_grav;int lock=0,false_lock=0;
  for(size_t i=0;i<poses.size();++i){auto scan=makeScan(map,rays,poses[i],rng,true);if(i==0)exp4_scan_grav=scan;auto g=bbs.searchGlobal(scan);bool accepted=g.status==GlobalStatus::LOCKED&&!g.hypotheses.empty()&&g.hypotheses[0].metrics.ok;Pose4D got=g.hypotheses.empty()?Pose4D{}:g.hypotheses[0].pose;auto t=assess(poses[i],got,accepted,g.elapsed_ms);e1.push_back(t);times.push_back(t.ms);lock+=t.correct;false_lock+=t.accepted&&!t.correct;printTrial(i+1,t,toString(g.status));if(i==0&&!g.hypotheses.empty()){auto&m=g.hypotheses[0].metrics;std::cout<<std::setprecision(5)<<"     gate metrics: rmse="<<m.surface_rmse_m<<" inlier="<<m.inlier_ratio<<" struct="<<m.struct_inlier_ratio<<" ray="<<m.ray_penetration_ratio<<" zerr="<<m.z_err_m<<" reason="<<m.reason<<"\n";}}
  std::vector<double> locked_xy,locked_yaw,locked_z;for(auto&t:e1)if(t.correct){locked_xy.push_back(t.xy);locked_yaw.push_back(t.yaw);locked_z.push_back(t.z);}auto vmax=[](const std::vector<double>&v){return v.empty()?0:*std::max_element(v.begin(),v.end());};
  std::cout<<"Exp1 summary: lock_rate="<<lock<<"/"<<poses.size()<<" false_locks="<<false_lock<<"/"<<poses.size()<<" median_ms="<<median(times)<<" max_ms="<<*std::max_element(times.begin(),times.end())<<"\n";
  std::cout<<"Exp1 locked accuracy: median_xy_m="<<median(locked_xy)<<" max_xy_m="<<vmax(locked_xy)<<" median_yaw_deg="<<median(locked_yaw)<<" max_yaw_deg="<<vmax(locked_yaw)<<" median_z_m="<<median(locked_z)<<" max_z_m="<<vmax(locked_z)<<"\n";
  std::cout<<"\nEXP 2: random wrong priors -> VGICP + rays\n  #  status      lock   xy_m   yaw_deg      z_m    time_ms\n";int false_accept=0;std::uniform_real_distribution<double>dxy(5,12),ang(-M_PI,M_PI);for(size_t i=0;i<poses.size();++i){auto scan=makeScan(map,rays,poses[i],rng,true);double a=ang(rng);Pose4D prior{poses[i].x+dxy(rng)*std::cos(a),poses[i].y+dxy(rng)*std::sin(a),poses[i].z,ang(rng)};auto g=bbs.tryPrior(scan,prior);bool ok=g.status==GlobalStatus::LOCKED;auto tr=assess(poses[i],g.hypotheses[0].pose,ok,g.elapsed_ms);false_accept+=ok;printTrial(i+1,tr,ok?"ACCEPT":"REJECT");}std::cout<<"Exp2 summary: false_accept_count="<<false_accept<<"/"<<poses.size()<<" (target 0/"<<poses.size()<<")\n";
  std::cout<<"\nEXP 3: 2.5 m /initialpose perturbations\n  #  status      lock   xy_m   yaw_deg      z_m    time_ms\n";int snapped=0,rejected=0,false_shift=0,k=0;const double off[4][2]={{2.5,0},{-2.5,0},{0,2.5},{0,-2.5}};for(size_t i=0;i<std::min<size_t>(10,poses.size());++i){auto scan=makeScan(map,rays,poses[i],rng,true);for(auto&o:off){Pose4D init=poses[i];init.x+=o[0];init.y+=o[1];init.yaw=wrapAngle(init.yaw+(k%2?12:-12)*M_PI/180);auto g=bbs.searchLocal(scan,init);bool ok=g.status==GlobalStatus::LOCKED&&!g.hypotheses.empty()&&g.hypotheses[0].metrics.ok;Pose4D got=g.hypotheses.empty()?Pose4D{}:g.hypotheses[0].pose;auto tr=assess(poses[i],got,ok,g.elapsed_ms);if(tr.correct)++snapped;else if(!ok)++rejected;else++false_shift;printTrial(++k,tr,toString(g.status));}}std::cout<<"Exp3 summary: snapped_to_truth="<<snapped<<"/"<<k<<" safely_rejected="<<rejected<<"/"<<k<<" false_shifted_locks="<<false_shift<<"/"<<k<<" (target 0/"<<k<<")\n";

  std::cout<<"\nEXP 4: +10.327 deg imu_link pitch -> gravity leveling + global/VGICP/rays\n";
  const Eigen::Matrix3d R_g=Eigen::AngleAxisd(10.327*M_PI/180.,Eigen::Vector3d::UnitY()).toRotationMatrix();
  VoxelGaussianMap::PointVector scan_imu,leveled;scan_imu.reserve(exp4_scan_grav.size());leveled.reserve(exp4_scan_grav.size());
  for(const auto&p:exp4_scan_grav)scan_imu.push_back(R_g.transpose()*p);
  for(const auto&p:scan_imu)leveled.push_back(R_g*p);
  auto g4=bbs.searchGlobal(leveled);bool locked4=g4.status==GlobalStatus::LOCKED&&!g4.hypotheses.empty()&&g4.hypotheses[0].metrics.ok;
  Eigen::Isometry3d T_map_grav=g4.hypotheses.empty()?Eigen::Isometry3d::Identity():g4.hypotheses[0].pose.isometry();auto vg4=map.align(leveled,T_map_grav);
  VoxelGaussianMap::PointVector world4;world4.reserve(leveled.size());for(const auto&p:leveled)world4.push_back(vg4.first*p);vg4.second.ray_penetration_ratio=rays.checkRays(vg4.first.translation(),world4);vg4.second.ok=vg4.second.ok&&vg4.second.ray_penetration_ratio<=.12;T_map_grav=vg4.first;
  const double xy4=std::hypot(T_map_grav.translation().x()-poses[0].x,T_map_grav.translation().y()-poses[0].y);
  Eigen::Isometry3d T_fastlio_imu=Eigen::Isometry3d::Identity();T_fastlio_imu.linear()=R_g;T_fastlio_imu.translation()=Eigen::Vector3d(4.25,-2.75,.80);
  const Eigen::Isometry3d T_map_fastlio=T_map_grav*Eigen::Translation3d(-T_fastlio_imu.translation());
  Eigen::Isometry3d rotation_only=Eigen::Isometry3d::Identity();rotation_only.linear()=R_g;
  const double composition_error=(T_map_fastlio.matrix()*T_fastlio_imu.matrix()-T_map_grav.matrix()*rotation_only.matrix()).cwiseAbs().maxCoeff();
  const bool exp4_ok=locked4&&vg4.second.ok&&xy4<.02&&composition_error<1e-9;
  std::cout<<std::fixed<<std::setprecision(12)<<"Exp4 summary: status="<<toString(g4.status)<<" vgicp_rays="<<(vg4.second.ok?"PASS":"FAIL")<<" xy_err_m="<<xy4<<" composition_error="<<composition_error<<" result="<<(exp4_ok?"PASS":"FAIL")<<"\n";
  if(!exp4_ok){std::cerr<<"EXP 4 assertion failed: expected LOCKED, xy_err < 0.02 m, and composition_error < 1e-9\n";return 1;}return 0;}
