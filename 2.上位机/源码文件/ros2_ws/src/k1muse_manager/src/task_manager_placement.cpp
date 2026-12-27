#include "k1muse_manager/task_manager_node_impl.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace k1muse_manager
{
Point3 TaskManagerNode::restock_release_tcp(double x,double y,double yaw,double lift) const
{
  const auto & r=*active_->restock;
  const auto & box=restock_config_.boxes.at(cargo_drugs_[r.slot]);
  const auto & cam=*config_.geometry.camera_rotation;
  const double forward=r.layer->release_y+box.offset[1],right=r.release_x+box.offset[0];
  const double dx=r.ox+std::cos(r.yaw)*forward+std::sin(r.yaw)*right-x;
  const double dy=r.oy+std::sin(r.yaw)*forward-std::cos(r.yaw)*right-y;
  const auto & xy=*config_.geometry.camera_xy;
  const tf2::Vector3 base(std::cos(yaw)*dx+std::sin(yaw)*dy-xy[0],
    -std::sin(yaw)*dx+std::cos(yaw)*dy-xy[1],
    r.layer->target->height_m+box.offset[2]-r.camera_z-(lift-r.anchor_lift));
  tf2::Transform arm;tf2::fromMsg(*r.optical_to_arm,arm);
  const auto point=arm*(tf2::Matrix3x3(tf2::Quaternion(cam[0],cam[1],cam[2],cam[3])).transpose()*base);
  return {point.x(),point.y(),point.z()};
}


void TaskManagerNode::send_placement(
  const std::string & id, size_t source, const Point3 & tcp, bool front)
{
  // Cargo indices are hand, right, left. Protocol command numbers order the trays differently.
  constexpr std::array<uint8_t,3> shelf{
    ArmGoal::FRONT_PLACE_FROM_HOLD,ArmGoal::FRONT_PLACE_FROM_RIGHT,ArmGoal::FRONT_PLACE_FROM_LEFT};
  constexpr std::array<uint8_t,3> platform{
    ArmGoal::TOP_PLACE_FROM_HOLD,ArmGoal::TOP_PLACE_FROM_RIGHT,ArmGoal::TOP_PLACE_FROM_LEFT};
  ArmGoal goal;
  goal.command=(front?shelf:platform)[source];
  goal.x=tcp[0];goal.y=tcp[1];goal.z=tcp[2];
  goal.expected_lift_z_m=lift_status_->current_z;
  active_->step_started=Clock::now();
  send_arm({id,goal});
}
}  // namespace k1muse_manager
