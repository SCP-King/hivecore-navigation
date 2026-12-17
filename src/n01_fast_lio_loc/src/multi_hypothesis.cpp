#include "n01_fast_lio_loc/multi_hypothesis.hpp"
#include <algorithm>
#include <cmath>
namespace n01_fast_lio_loc {
void MultiHypothesisTracker::initialize(const std::vector<GlobalHypothesis>&c){hypotheses_.clear();double sum=0;for(auto&h:c){if(!h.metrics.ok)continue;double w=std::max(1e-9,h.occupancy_score);hypotheses_.push_back({h.pose,w,h.metrics});sum+=w;}for(auto&h:hypotheses_)h.weight/=sum;}
void MultiHypothesisTracker::update(const Eigen::Isometry3d&rel,const VoxelGaussianMap::PointVector&scan){std::vector<TrackedHypothesis> next;double sum=0;for(auto&h:hypotheses_){Eigen::Isometry3d pred=h.pose.isometry()*rel;auto a=map_.align(scan,pred);VoxelGaussianMap::PointVector world;world.reserve(scan.size());for(auto&p:scan)world.push_back(a.first*p);a.second.ray_penetration_ratio=rays_.checkRays(a.first.translation(),world);a.second.ok=a.second.ok&&a.second.ray_penetration_ratio<=.12;double likelihood=a.second.ok?std::exp(-a.second.surface_rmse_m*a.second.surface_rmse_m/(2*.04*.04))*(.2+.8*a.second.inlier_ratio):1e-6;double w=h.weight*likelihood;if(w>1e-5){next.push_back({Pose4D::fromIsometry(a.first),w,a.second});sum+=w;}}if(sum>0)for(auto&h:next)h.weight/=sum;std::sort(next.begin(),next.end(),[](auto&a,auto&b){return a.weight>b.weight;});if(next.size()>8)next.resize(8);hypotheses_=std::move(next);}
bool MultiHypothesisTracker::locked()const{return !hypotheses_.empty()&&hypotheses_[0].weight>.80&&(hypotheses_.size()==1||hypotheses_[0].weight-hypotheses_[1].weight>.35);}
} // namespace n01_fast_lio_loc
