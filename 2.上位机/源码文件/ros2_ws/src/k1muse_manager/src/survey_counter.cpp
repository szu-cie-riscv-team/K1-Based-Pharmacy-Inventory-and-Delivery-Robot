#include "k1muse_manager/survey_counter.hpp"
#include <algorithm>
#include <cmath>

namespace k1muse_manager
{
void ShelfCounter::reset(unsigned confirmations, double match_distance_m)
{
  confirmations_=confirmations;
  match_distance_m_=match_distance_m;
  last_frame_=0;
  provisional_=0;
  left_.reset();
  right_.reset();
  records_.clear();
}
bool ShelfCounter::inside(double position) const
{
  return (!left_ || position>*left_) && (!right_ || position<*right_);
}
void ShelfCounter::set_boundary(bool left, double position)
{
  (left?left_:right_)=position;
  provisional_=0;
  for(const auto & record:records_) {
    if(record.observations==confirmations_ && inside(record.position)) {++provisional_;}
  }
}
void ShelfCounter::observe_boxes(int64_t ns, std::vector<double> positions)
{
  if(ns<=last_frame_) {return;}
  last_frame_=ns;
  std::sort(positions.begin(),positions.end());
  for(const double position:positions) {
    Record * nearest=nullptr;
    double best=match_distance_m_;
    for(auto & record:records_) {
      if(record.last_frame==ns) {continue;}
      const double distance=std::abs(record.position-position);
      if(distance<best || (distance==best && (!nearest || record.position<nearest->position))) {
        nearest=&record;
        best=distance;
      }
    }
    if(!nearest) {
      records_.push_back({position,ns,0});
      nearest=&records_.back();
    }
    nearest->last_frame=ns;
    if(nearest->observations<confirmations_) {
      ++nearest->observations;
      if(nearest->observations==confirmations_ && inside(nearest->position)) {++provisional_;}
    }
  }
}
ShelfCounter::Result ShelfCounter::finalize() const
{
  if(!left_ || !right_) {return {false,0,"boundary_missing"};}
  if(*left_>=*right_) {return {false,0,"boundary_order"};}
  return {true,provisional_,""};
}
}  // namespace k1muse_manager
