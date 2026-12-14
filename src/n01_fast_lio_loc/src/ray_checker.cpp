#include "n01_fast_lio_loc/ray_checker.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace n01_fast_lio_loc {
namespace { int idx(double v,double r){return int(std::floor(v/r));} }
OccupancyRayChecker::OccupancyRayChecker(const VoxelGaussianMap&m,double r):res_(r),map_(&m){
  if(m.structurePoints().empty()) return;
  Eigen::Vector3d lo=m.structurePoints()[0],hi=lo;
  std::unordered_map<int64_t,uint16_t> counts;counts.reserve(m.structurePoints().size());
  for(auto&p:m.structurePoints()){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);++counts[VoxelGaussianMap::pack(idx(p.x(),r),idx(p.y(),r),idx(p.z(),r))];}
  ox_=idx(lo.x(),r)-1;oy_=idx(lo.y(),r)-1;oz_=idx(lo.z(),r)-1;nx_=idx(hi.x(),r)-ox_+2;ny_=idx(hi.y(),r)-oy_+2;nz_=idx(hi.z(),r)-oz_+2;
  const size_t n=size_t(nx_)*ny_*nz_;grid_.assign(n,0);
  for(auto&kv:counts)if(kv.second>=4){int x,y,z;VoxelGaussianMap::unpack(kv.first,x,y,z);if(inside(x,y,z))grid_[(size_t(z-oz_)*ny_+(y-oy_))*nx_+(x-ox_)]=uint8_t(std::min<uint16_t>(255,kv.second));}
}
bool OccupancyRayChecker::inside(int x,int y,int z)const{return x>=ox_&&y>=oy_&&z>=oz_&&x<ox_+nx_&&y<oy_+ny_&&z<oz_+nz_;}
uint8_t OccupancyRayChecker::at(int x,int y,int z)const{return inside(x,y,z)?grid_[(size_t(z-oz_)*ny_+(y-oy_))*nx_+(x-ox_)]:0;}

double OccupancyRayChecker::checkRays(const Eigen::Vector3d&o,const VoxelGaussianMap::PointVector&pts)const{
  std::vector<size_t> candidates;candidates.reserve(pts.size());for(size_t i=0;i<pts.size();++i){double d=(pts[i]-o).norm();double dz=pts[i].z()-map_->localFloorZ(pts[i].x(),pts[i].y());if(d>=1.5&&d<=12&&dz>=.20&&dz<=2.10)candidates.push_back(i);}if(candidates.empty())return 0;
  const size_t step=std::max<size_t>(1,candidates.size()/350),limit=std::min<size_t>(350,(candidates.size()+step-1)/step);size_t penetrated=0,tested=0;
  for(size_t jj=0;jj<candidates.size()&&tested<limit;jj+=step,++tested){Eigen::Vector3d d=pts[candidates[jj]]-o;double range=d.norm();d/=range;double t=.55,tend=range-.55;Eigen::Vector3d p=o+d*t;int x=idx(p.x(),res_),y=idx(p.y(),res_),z=idx(p.z(),res_);int sx=d.x()>=0?1:-1,sy=d.y()>=0?1:-1,sz=d.z()>=0?1:-1;
    auto init=[&](double pos,double dir,int cell,int s,double&tm,double&td){if(std::abs(dir)<1e-12){tm=td=std::numeric_limits<double>::infinity();}else{double boundary=(cell+(s>0?1:0))*res_;tm=t+(boundary-pos)/dir;td=res_/std::abs(dir);}};double tx,ty,tz,dx,dy,dz;init(p.x(),d.x(),x,sx,tx,dx);init(p.y(),d.y(),y,sy,ty,dy);init(p.z(),d.z(),z,sz,tz,dz);int consecutive=0;bool hit=false;
    while(t<tend){uint8_t occ=at(x,y,z);if(occ>=4)++consecutive;else consecutive=0;if(consecutive>=2||(occ>=8&&t<range-.55)){hit=true;break;}if(tx<=ty&&tx<=tz){t=tx;tx+=dx;x+=sx;}else if(ty<=tz){t=ty;ty+=dy;y+=sy;}else{t=tz;tz+=dz;z+=sz;}}
    if(hit)++penetrated;
  }return tested?double(penetrated)/tested:0;
}
} // namespace n01_fast_lio_loc
