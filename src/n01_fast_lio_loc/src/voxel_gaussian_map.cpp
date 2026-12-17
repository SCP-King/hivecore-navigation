#include "n01_fast_lio_loc/voxel_gaussian_map.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_set>
#include <omp.h>

namespace n01_fast_lio_loc {
namespace {
constexpr int BIAS = 1 << 20;
int vi(double x, double s) { return static_cast<int>(std::floor(x/s)); }
double percentile(std::vector<double> v, double q) {
  if (v.empty()) return 0;
  const size_t k=std::min(v.size()-1,size_t(q*(v.size()-1)));
  std::nth_element(v.begin(),v.begin()+k,v.end()); return v[k];
}
struct Acc { Eigen::Vector3d s{Eigen::Vector3d::Zero()}; Eigen::Matrix3d ss{Eigen::Matrix3d::Zero()}; uint32_t n{0}; };
}

int64_t VoxelGaussianMap::pack(int x,int y,int z) {
  const uint64_t mask=(1u<<21)-1;
  return static_cast<int64_t>(((uint64_t)(x+BIAS)&mask)<<42 | ((uint64_t)(y+BIAS)&mask)<<21 | ((uint64_t)(z+BIAS)&mask));
}
void VoxelGaussianMap::unpack(int64_t k,int &x,int &y,int &z) {
  const uint64_t u=k, mask=(1u<<21)-1; x=int((u>>42)&mask)-BIAS; y=int((u>>21)&mask)-BIAS; z=int(u&mask)-BIAS;
}

bool VoxelGaussianMap::load(const std::string &path, std::string *error) {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  if (pcl::io::loadPCDFile(path,cloud)<0) { if(error)*error="cannot load PCD: "+path; return false; }
  raw_points_.clear(); raw_points_.reserve(cloud.size());
  min_bound_.setConstant(std::numeric_limits<double>::infinity()); max_bound_=-min_bound_;
  for(const auto&p:cloud) if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)) { Eigen::Vector3d v(p.x,p.y,p.z); raw_points_.push_back(v); min_bound_=min_bound_.cwiseMin(v); max_bound_=max_bound_.cwiseMax(v); }
  if(raw_points_.empty()){if(error)*error="PCD has no finite XYZ points";return false;}
  ground_=GroundPlane::load(path+".n01.json");
  std::vector<double> allz; allz.reserve(raw_points_.size()); for(auto&p:raw_points_)allz.push_back(p.z());
  global_floor_=percentile(allz,0.05);
  std::unordered_map<int64_t,std::vector<double>> zcells;
  for(auto&p:raw_points_) zcells[pack(vi(p.x(),1),vi(p.y(),1),0)].push_back(p.z());
  floors_.clear(); for(auto &kv:zcells) if(kv.second.size()>=5) floors_[kv.first]=percentile(std::move(kv.second),0.05);
  structure_points_.clear(); structure_points_.reserve(raw_points_.size()/2);
  for(auto&p:raw_points_){double dz=p.z()-localFloorZ(p.x(),p.y()); if(dz>=.18&&dz<=2.20)structure_points_.push_back(p);}
  coarse_=buildMap(raw_points_,.50); fine_=buildMap(raw_points_,0.15);
  return true;
}

double VoxelGaussianMap::localFloorZ(double x,double y) const {
  auto it=floors_.find(pack(vi(x,1),vi(y,1),0));
  if (ground_.valid) {
    const double plane_z=ground_.z(x,y);
    if(it!=floors_.end() && std::abs(it->second-plane_z)<=.35)return it->second;
    return plane_z;
  }
  return it!=floors_.end()?it->second:global_floor_;
}
double VoxelGaussianMap::scanFloorZ(const PointVector&s) const { std::vector<double> z;z.reserve(s.size());for(auto&p:s)z.push_back(p.z());return percentile(std::move(z),.02); }

VoxelGaussianMap::GridMap VoxelGaussianMap::buildMap(const PointVector&pts,double vs) const {
  std::unordered_map<int64_t,Acc>a;a.reserve(pts.size()/3);
  for(auto&p:pts){auto&v=a[pack(vi(p.x(),vs),vi(p.y(),vs),vi(p.z(),vs))];v.s+=p;v.ss+=p*p.transpose();++v.n;}
  GridMap out;out.voxel=vs;
  if(a.empty())return out;
  int minx=std::numeric_limits<int>::max(),miny=minx,minz=minx,maxx=std::numeric_limits<int>::min(),maxy=maxx,maxz=maxx;
  for(const auto&kv:a){int x,y,z;unpack(kv.first,x,y,z);minx=std::min(minx,x);miny=std::min(miny,y);minz=std::min(minz,z);maxx=std::max(maxx,x);maxy=std::max(maxy,y);maxz=std::max(maxz,z);}
  out.ox=minx-1;out.oy=miny-1;out.oz=minz-1;out.nx=maxx-minx+3;out.ny=maxy-miny+3;out.nz=maxz-minz+3;
  const size_t cells=size_t(out.nx)*size_t(out.ny)*size_t(out.nz);
  out.index_grid.assign(cells,-1);out.voxels.reserve(a.size());
  for(auto&kv:a)if(kv.second.n>=3){auto&A=kv.second;VoxelGaussian v;v.count=A.n;v.mean=A.s/double(A.n);
    v.covariance=A.ss/double(A.n)-v.mean*v.mean.transpose();v.covariance=(v.covariance+v.covariance.transpose())*.5;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(v.covariance);if(es.info()!=Eigen::Success)continue;
    Eigen::Vector3d ev=es.eigenvalues().cwiseMax(1e-9);v.normal=es.eigenvectors().col(0).normalized();
    const double hi=std::max(ev[2],1e-3);ev=ev.cwiseMax(std::max(1e-6,1e-3*hi));
    v.covariance=es.eigenvectors()*ev.asDiagonal()*es.eigenvectors().transpose();v.info=v.covariance.inverse();
    v.planar=ev[0]/ev[2]<.12;int x,y,z;unpack(kv.first,x,y,z);
    const size_t gi=(size_t(z-out.oz)*out.ny+(y-out.oy))*out.nx+(x-out.ox);
    out.index_grid[gi]=static_cast<int32_t>(out.voxels.size());out.voxels.push_back(v);
  }return out;
}

VoxelGaussianMap::PointVector downsampleScan(const VoxelGaussianMap::PointVector &p, double leaf, size_t cap) {
  VoxelGaussianMap::PointVector out;out.reserve(std::min(cap,p.size()));std::unordered_set<int64_t> seen;seen.reserve(p.size());
  const size_t stride=std::max<size_t>(1,p.size()/(cap*3+1));
  for(size_t i=0;i<p.size()&&out.size()<cap;i+=stride){auto&q=p[i];auto k=VoxelGaussianMap::pack(vi(q.x(),leaf),vi(q.y(),leaf),vi(q.z(),leaf));if(seen.insert(k).second)out.push_back(q);}return out;
}

VoxelGaussianMap::PointVector VoxelGaussianMap::downsample(const PointVector&p,double leaf,size_t cap)const{
  return downsampleScan(p, leaf, cap);
}

const VoxelGaussian *VoxelGaussianMap::nearestVoxel(const GridMap&m,double vs,const Eigen::Vector3d&q,int radius,Eigen::Vector3d*r)const{
  const VoxelGaussian*best=nullptr;double bd=1e100;Eigen::Vector3d br;
  int x=vi(q.x(),vs),y=vi(q.y(),vs),z=vi(q.z(),vs);
  for(int dx=-radius;dx<=radius;++dx)for(int dy=-radius;dy<=radius;++dy)for(int dz=-radius;dz<=radius;++dz){auto*v=m.at(x+dx,y+dy,z+dz);if(!v)continue;Eigen::Vector3d d=q-v->mean;double e=d.squaredNorm();if(e<bd){bd=e;best=v;br=d;}}
  if(r&&best)*r=br;
  return best;
}

void VoxelGaussianMap::optimize(const PointVector&scan,const GridMap&m,double vs,int iterations,bool allow_z,double sf,Eigen::Isometry3d&T)const{
  Pose4D p=Pose4D::fromIsometry(T);double lambda=1e-3;
  for(int iter=0;iter<iterations;++iter){Eigen::Matrix4d H=Eigen::Matrix4d::Zero();Eigen::Vector4d g=Eigen::Vector4d::Zero();double cost=0;int used=0;
    const double c=std::cos(p.yaw),s=std::sin(p.yaw);
    for(size_t i=0;i<scan.size();++i){const auto&q0=scan[i];Eigen::Vector3d rp(c*q0.x()-s*q0.y(),s*q0.x()+c*q0.y(),q0.z());Eigen::Vector3d q=rp+Eigen::Vector3d(p.x,p.y,p.z),r;auto*v=nearestVoxel(m,vs,q,1,&r);if(!v)continue;double e2=r.dot(v->info*r);if(!std::isfinite(e2)||e2>25)continue;double e=std::sqrt(std::max(0.,e2)),w=e<=1.5?1.:1.5/e;Eigen::Matrix<double,3,4>J;J.setZero();J.leftCols<3>().setIdentity();J.col(3)=Eigen::Vector3d(-rp.y(),rp.x(),0);H+=w*J.transpose()*v->info*J;g+=w*J.transpose()*v->info*r;cost+=w*e2;++used;}
    (void)cost;if(used<20)break;H.diagonal().array()+=lambda*(H.diagonal().array()+1.0);if(!allow_z){H.row(2).setZero();H.col(2).setZero();H(2,2)=1;g(2)=0;}
    Eigen::Vector4d d=-H.ldlt().solve(g);if(!d.allFinite())break;d[0]=std::clamp(d[0],-.35,.35);d[1]=std::clamp(d[1],-.35,.35);d[2]=std::clamp(d[2],-.15,.15);d[3]=std::clamp(d[3],-.15,.15);
    p.x+=d[0];p.y+=d[1];p.z+=d[2];p.yaw=wrapAngle(p.yaw+d[3]);double expected=localFloorZ(p.x,p.y)-sf;p.z=std::clamp(p.z,expected-.25,expected+.25);if(d.norm()<1e-5)break;
  }T=p.isometry();
}

std::pair<Eigen::Isometry3d,AlignmentMetrics> VoxelGaussianMap::align(const PointVector&scan,const Eigen::Isometry3d&init,bool ctf,bool allowz,bool tracking_mode)const{
  auto ds=downsample(scan,0.10,3000);Eigen::Isometry3d T=Pose4D::fromIsometry(init).isometry();double sf=scanFloorZ(ds);
  if(ctf) optimize(ds,coarse_,.5,15,allowz,sf,T);
  optimize(ds,fine_,fine_.voxel,20,allowz,sf,T);
  return {T,evaluateContinuous(ds,T,tracking_mode)};
}

AlignmentMetrics VoxelGaussianMap::evaluateContinuous(const PointVector&scan,const Eigen::Isometry3d&T,bool tracking_mode)const{
  AlignmentMetrics m;if(scan.empty()){m.reason="empty scan";return m;}const double sf=scanFloorZ(scan);double sum=0;size_t in=0,found=0,st=0,stin=0;Eigen::Matrix2d H=Eigen::Matrix2d::Zero();
  for(auto&p:scan){Eigen::Vector3d q=T*p,r;auto*v=nearestVoxel(fine_,fine_.voxel,q,1,&r);if(!v)continue;++found;double d=v->planar?std::abs(v->normal.dot(r)):r.norm();bool hit=d<=.20;if(hit){++in;sum+=d*d;}double dz=p.z()-sf;if(dz>=.18&&dz<=2.2){++st;if(hit)++stin;}if(v->planar&&hit){Eigen::Vector2d n=v->normal.head<2>();H+=n*n.transpose();}}
  m.inlier_ratio=double(in)/scan.size();m.struct_inlier_ratio=st?double(stin)/st:0;m.surface_rmse_m=in?std::sqrt(sum/in):1e9;Pose4D p=Pose4D::fromIsometry(T);m.z_err_m=std::abs(p.z-(localFloorZ(p.x,p.y)-sf));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>es(H);if(es.info()==Eigen::Success&&es.eigenvalues()[1]>1e-9){m.degeneracy_ratio=es.eigenvalues()[0]/es.eigenvalues()[1];m.degenerate_axis=es.eigenvectors().col(0);}
  m.ok = found > 20 && m.surface_rmse_m <= 0.075 &&
         m.inlier_ratio >= (tracking_mode ? 0.45 : 0.65) &&
         m.struct_inlier_ratio >= (tracking_mode ? 0.40 : 0.55) && m.z_err_m <= 0.30;
  m.reason=m.ok?"ok":(found<=20?"insufficient overlap":"continuous gates failed");return m;
}
} // namespace n01_fast_lio_loc
