#include "n01_fast_lio_loc/bbs3d_global.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <queue>
#include <omp.h>

namespace n01_fast_lio_loc {
VoxelGaussianMap::PointVector downsampleScan(const VoxelGaussianMap::PointVector &p, double leaf, size_t cap);
namespace {
int fi(double v,double s){return int(std::floor(v/s));}
int floorDiv(int a,int b){int q=a/b,r=a%b;return q-((r!=0)&&((r<0)!=(b<0)));}
struct Node{int level,tx,ty,yawbin;double ub,z;};
struct Less{bool operator()(const Node&a,const Node&b)const{return a.ub<b.ub;}};
}
const char*toString(GlobalStatus s){return s==GlobalStatus::LOCKED?"LOCKED":s==GlobalStatus::AMBIGUOUS?"AMBIGUOUS":"REJECTED";}
BBS3DGlobal::BBS3DGlobal(const VoxelGaussianMap&m,const OccupancyRayChecker&r):map_(m),rays_(r){
  for(int l=0;l<4;++l){const double vs=.25*(1<<l);auto&g=pyramid_[l];g.ox=fi(m.minBound().x(),vs)-1;g.oy=fi(m.minBound().y(),vs)-1;g.oz=fi(m.minBound().z(),vs)-1;g.nx=fi(m.maxBound().x(),vs)-g.ox+2;g.ny=fi(m.maxBound().y(),vs)-g.oy+2;g.nz=fi(m.maxBound().z(),vs)-g.oz+2;g.cells.assign(size_t(g.nx)*g.ny*g.nz,0);for(const auto&p:m.structurePoints()){int x=fi(p.x(),vs),y=fi(p.y(),vs),z=fi(p.z(),vs);if(x>=g.ox&&y>=g.oy&&z>=g.oz&&x<g.ox+g.nx&&y<g.oy+g.ny&&z<g.oz+g.nz)g.cells[(size_t(z-g.oz)*g.ny+(y-g.oy))*g.nx+(x-g.ox)]=1;}}
}
double BBS3DGlobal::score(const VoxelGaussianMap::PointVector&s,double x,double y,double z,double yaw,int l)const{
  if(s.empty()) return 0;
  double c=std::cos(yaw),sn=std::sin(yaw),vs=.25*(1<<l);size_t hit=0,n=0;const size_t stride=std::max<size_t>(1,s.size()/250);
  for(size_t i=0;i<s.size();i+=stride){auto&p=s[i];Eigen::Vector3d q(c*p.x()-sn*p.y()+x,sn*p.x()+c*p.y()+y,p.z()+z);hit+=pyramid_[l].contains(fi(q.x(),vs),fi(q.y(),vs),fi(q.z(),vs));++n;}return n?double(hit)/n:0;
}
GlobalResult BBS3DGlobal::searchGlobal(const VoxelGaussianMap::PointVector&scan,int topk)const{
  std::vector<int> yaws(36);for(int i=0;i<36;++i)yaws[i]=i*2;
  return searchWindow(scan,map_.minBound().x()-2,map_.maxBound().x()+2,
                      map_.minBound().y()-2,map_.maxBound().y()+2,yaws,topk,topk);
}
GlobalResult BBS3DGlobal::searchLocal(const VoxelGaussianMap::PointVector&scan,const Pose4D&prior,double radius,double yaw_radius)const{
  std::vector<int> yaws;const int center=int(std::llround(wrapAngle(prior.yaw)*36./M_PI));
  const int half=std::max(1,int(std::ceil(yaw_radius*36./M_PI)));
  for(int d=-half;d<=half;++d){int b=(center+d)%72;if(b<0)b+=72;yaws.push_back(b);}
  return searchWindow(scan,prior.x-radius,prior.x+radius,prior.y-radius,prior.y+radius,yaws,10,3);
}
GlobalResult BBS3DGlobal::tryPrior(const VoxelGaussianMap::PointVector&scan,const Pose4D&prior)const{
  const auto begin=std::chrono::steady_clock::now();GlobalResult out;auto aligned=map_.align(scan,prior.isometry());
  VoxelGaussianMap::PointVector world;world.reserve(scan.size());for(const auto&q:scan)world.push_back(aligned.first*q);
  aligned.second.ray_penetration_ratio=rays_.checkRays(aligned.first.translation(),world);
  const double ray_limit = (aligned.second.inlier_ratio >= 0.80 && aligned.second.struct_inlier_ratio >= 0.85) ? 0.35 : 0.25;
  aligned.second.ok = aligned.second.ok && aligned.second.ray_penetration_ratio <= ray_limit;
  if(!aligned.second.ok&&aligned.second.reason=="ok")aligned.second.reason="ray gate failed";
  out.hypotheses.push_back({Pose4D::fromIsometry(aligned.first),0,aligned.second});out.status=aligned.second.ok?GlobalStatus::LOCKED:GlobalStatus::REJECTED;
  out.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();return out;
}
GlobalResult BBS3DGlobal::searchWindow(const VoxelGaussianMap::PointVector&scan,double minx,double maxx,double miny,double maxy,const std::vector<int>&yaw_bins,int topk,int refine_k)const{
  auto begin=std::chrono::steady_clock::now();GlobalResult out;if(scan.empty()||yaw_bins.empty())return out;double sf=map_.scanFloorZ(downsampleScan(scan, 0.10, 3000));VoxelGaussianMap::PointVector structural;structural.reserve(scan.size());for(auto&p:scan){double dz=p.z()-sf;if(dz>=.18&&dz<=2.2)structural.push_back(p);}if(structural.size()<20)structural=scan;
  int ax=fi(minx,.25),bx=int(std::ceil(maxx/.25)),ay=fi(miny,.25),by=int(std::ceil(maxy/.25));std::vector<Node> roots;
  for(int yaw:yaw_bins)for(int x=floorDiv(ax,8)*8;x<=bx;x+=8)for(int y=floorDiv(ay,8)*8;y<=by;y+=8)roots.push_back({3,x,y,yaw,0,0});
#pragma omp parallel for schedule(dynamic,32)
  for(size_t i=0;i<roots.size();++i){auto&n=roots[i];double x=n.tx*.25,y=n.ty*.25;n.z=map_.localFloorZ(x,y)-sf;n.ub=score(structural,x,y,n.z,n.yawbin*M_PI/36.,3);}
  std::priority_queue<Node,std::vector<Node>,Less>pq(Less{},std::move(roots));std::vector<Node>leaves;double best=-1;size_t popped=0;const size_t pop_limit=250000;
  while(!pq.empty()&&leaves.size()<size_t(topk)&&popped++<pop_limit){Node n=pq.top();pq.pop();if(best>=0&&n.ub<.55*best)break;if(n.level>0){int step=1<<(n.level-1);for(int dx:{0,step})for(int dy:{0,step}){Node c{n.level-1,n.tx+dx,n.ty+dy,n.yawbin,0,0};double x=c.tx*.25,y=c.ty*.25;if(x<minx-.5||x>maxx+.5||y<miny-.5||y>maxy+.5)continue;c.z=map_.localFloorZ(x,y)-sf;c.ub=score(structural,x,y,c.z,c.yawbin*M_PI/36.,c.level);pq.push(c);}}else{bool distinct=true;for(auto&a:leaves){double d=std::hypot((n.tx-a.tx)*.25,(n.ty-a.ty)*.25);double da=std::abs(wrapAngle((n.yawbin-a.yawbin)*M_PI/36.));if(d<1.0&&da<20*M_PI/180.){distinct=false;break;}}if(distinct){leaves.push_back(n);best=std::max(best,n.ub);}}
  }
  const size_t nr=std::min(leaves.size(),size_t(std::max(1,refine_k)));out.hypotheses.resize(nr);
#pragma omp parallel for schedule(dynamic)
  for(size_t i=0;i<nr;++i){auto&n=leaves[i];Pose4D seed{n.tx*.25,n.ty*.25,n.z,n.yawbin*M_PI/36.};auto aligned=map_.align(scan,seed.isometry());Pose4D p=Pose4D::fromIsometry(aligned.first);VoxelGaussianMap::PointVector world;world.reserve(scan.size());for(auto&q:scan)world.push_back(aligned.first*q);aligned.second.ray_penetration_ratio=rays_.checkRays(aligned.first.translation(),world);
    const double ray_limit = (aligned.second.inlier_ratio >= 0.80 && aligned.second.struct_inlier_ratio >= 0.85) ? 0.35 : 0.25;
    aligned.second.ok = aligned.second.ok && aligned.second.ray_penetration_ratio <= ray_limit;
    if(!aligned.second.ok&&aligned.second.reason=="ok")aligned.second.reason="ray gate failed";
    out.hypotheses[i]={p,n.ub,aligned.second};}
  std::sort(out.hypotheses.begin(),out.hypotheses.end(),[](auto&a,auto&b){if(a.metrics.ok!=b.metrics.ok)return a.metrics.ok>b.metrics.ok;if(a.metrics.surface_rmse_m!=b.metrics.surface_rmse_m)return a.metrics.surface_rmse_m<b.metrics.surface_rmse_m;return a.occupancy_score>b.occupancy_score;});
  int passing=0;bool distinct_passing=false;for(const auto&h:out.hypotheses)if(h.metrics.ok){++passing;if(&h!=&out.hypotheses[0]&&out.hypotheses[0].metrics.ok&&(std::hypot(h.pose.x-out.hypotheses[0].pose.x,h.pose.y-out.hypotheses[0].pose.y)>=1.0||std::abs(wrapAngle(h.pose.yaw-out.hypotheses[0].pose.yaw))>=20*M_PI/180.))distinct_passing=true;}if(passing==0)out.status=GlobalStatus::REJECTED;else if(distinct_passing)out.status=GlobalStatus::AMBIGUOUS;else out.status=GlobalStatus::LOCKED;
  out.elapsed_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();return out;
}
} // namespace n01_fast_lio_loc
