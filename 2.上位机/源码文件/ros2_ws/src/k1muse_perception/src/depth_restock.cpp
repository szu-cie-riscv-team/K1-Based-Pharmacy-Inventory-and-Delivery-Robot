#include "k1muse_perception/depth_restock.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace k1muse_perception
{
namespace
{
using Json = nlohmann::json;
using Vector = std::array<double, 3>;
enum class Evidence {Free, Occupied, Unknown};

struct Observation
{
  const DepthImageView & depth;
  const sensor_msgs::msg::CameraInfo & camera;
  Vector translation;
  std::array<double, 4> rotation;
  double tolerance;
  std::optional<double> reference_y;

  double optical_depth(const Vector & point, double & measured) const
  {
    const auto & q = rotation;
    const Vector v{point[0] - translation[0], point[1] - translation[1], point[2] - translation[2]};
    const Vector cross{q[1]*v[2]-q[2]*v[1], q[2]*v[0]-q[0]*v[2], q[0]*v[1]-q[1]*v[0]};
    const Vector second{
      q[1]*cross[2]-q[2]*cross[1], q[2]*cross[0]-q[0]*cross[2], q[0]*cross[1]-q[1]*cross[0]};
    Vector optical;
    for (size_t i = 0; i < optical.size(); ++i) {optical[i] = v[i] + 2*(second[i] - q[3]*cross[i]);}
    if (optical[2] <= 0) {return 0;}
    double x = optical[0]/optical[2], y = optical[1]/optical[2];
    if (!camera.d.empty()) {
      const auto & d = camera.d;
      const double r2 = x*x+y*y;
      const double radial = 1+r2*(d[0]+r2*(d[1]+r2*(d.size()==5 ? d[4] : 0)));
      const double xd = x*radial+2*d[2]*x*y+d[3]*(r2+2*x*x);
      y = y*radial+d[2]*(r2+2*y*y)+2*d[3]*x*y;
      x = xd;
    }
    const double u = camera.k[0]*x+camera.k[2], w = camera.k[4]*y+camera.k[5];
    if (!std::isfinite(u) || !std::isfinite(w) ||
      u < .5 || w < .5 || u >= camera.width-.5 || w >= camera.height-.5) {return 0;}
    measured = depth.at(std::lround(u), std::lround(w));
    return optical[2];
  }

  Evidence ray(double x, double y, double z, bool support) const
  {
    double measured = 0;
    const double expected = optical_depth({x,y,z}, measured);
    if (expected == 0 || !std::isfinite(measured) || measured <= 0) {return Evidence::Unknown;}
    if (reference_y && translation[1]+(y-translation[1])*measured/expected>*reference_y+tolerance) {
      return Evidence::Unknown;
    }
    if (measured < expected-tolerance) {return support ? Evidence::Occupied : Evidence::Unknown;}
    if (support) {return measured <= expected+tolerance ? Evidence::Free : Evidence::Unknown;}
    if (measured > expected+tolerance) {return Evidence::Free;}
    return Evidence::Occupied;
  }
};
}

Json sample_restock(const DepthImageView & depth, const sensor_msgs::msg::CameraInfo & camera,
  const Json & request)
{
  if (request.at("frame_id") != camera.header.frame_id) {
    throw std::invalid_argument("restock depth frame mismatch");
  }
  const auto purpose = request.at("purpose").get<std::string>();
  const bool platform = purpose == "platform", selecting = purpose == "shelf_slot",
    confirming = purpose == "shelf_confirm";
  const auto bounds = request.at("bounds_m").get<std::array<double, 6>>();
  const auto support = selecting ? std::array<double, 2>{} : request.at("support_y_m").get<std::array<double, 2>>();
  const auto & transform = request.at("work_from_optical");
  const double cell = request.at("cell_m"), margin = request.at("evidence_margin_m");
  const double width = request.value("width_m", 0.0), start = request.value("start_x_m", bounds[0]);
  Observation observation{depth,camera,transform.at("translation_m").get<Vector>(),
    transform.at("rotation_xyzw").get<std::array<double,4>>(),margin,{}};
  if (request.contains("reference_y_m")) {observation.reference_y=request.at("reference_y_m").get<double>();}
  if (!std::isfinite(cell) || cell <= 0 || margin <= 0 || bounds[1]-bounds[0]<cell ||
    bounds[3]-bounds[2]<cell || bounds[5]<bounds[4] || (!selecting && support[1]-support[0]<cell) ||
    (selecting && (width<cell || bounds[5]-bounds[4]<margin+cell)) ||
    (!platform && !selecting && !confirming)) {
    throw std::invalid_argument("invalid restock depth geometry");
  }
  bool unknown = false;
  double usable_start = bounds[0];
  std::size_t confirmation_columns=0;
  const auto needed=static_cast<std::size_t>(std::max(1.,std::ceil((bounds[1]-bounds[0])/(3*cell))));
  const auto hits_box=[&](double x,double y,double z) {
    double measured=0;
    const double expected=observation.optical_depth({x,y,z},measured);
    if(expected<=0 || measured<=0) {return false;}
    const double scale=measured/expected;
    const auto & origin=observation.translation;
    const double hit_x=origin[0]+(x-origin[0])*scale;
    const double hit_y=origin[1]+(y-origin[1])*scale;
    const double hit_z=origin[2]+(z-origin[2])*scale;
    return hit_x>=bounds[0]-margin && hit_x<=bounds[1]+margin &&
      hit_y>=support[0]-margin && hit_y<=support[1]+margin &&
      hit_z>bounds[4]+margin && hit_z<=bounds[5]+margin;
  };
  for (double x=bounds[0]+cell/2; x<bounds[1]; x+=cell) {
    if (selecting && x-cell/2<start) {usable_start=x+cell/2;continue;}
    Evidence column = Evidence::Free;
    if (platform) {
      for (double y=support[0]+cell/2; y<support[1]; y+=cell) {
        const auto evidence=observation.ray(x,y,bounds[4],true);
        if (evidence==Evidence::Occupied) {return {{"state","present"}};}
        if (evidence!=Evidence::Free) {column=evidence;break;}
      }
    } else if (selecting) {
      for (double y=bounds[2]+cell/2; y<bounds[3] && column==Evidence::Free; y+=cell) {
        for (double z=bounds[4]+margin+cell/2; z<bounds[5]; z+=cell) {
          column=observation.ray(x,y,z,false);
          if (column!=Evidence::Free) {break;}
        }
      }
    } else {
      bool observed=false;
      for (double z=bounds[4]+margin+cell/2; z<bounds[5] && !observed; z+=cell) {
        observed=hits_box(x,support[0],z);
      }
      for (double y=support[0]+cell/2; y<support[1] && !observed; y+=cell) {
        observed=hits_box(x,y,bounds[5]);
      }
      if(observed && ++confirmation_columns>=needed) {return {{"state","confirmed"}};}
    }
    unknown |= column==Evidence::Unknown;
    if (column!=Evidence::Free) {usable_start=x+cell/2;continue;}
    const double usable_end=std::min(bounds[1],x+cell/2);
    if (selecting && usable_end-usable_start>=width) {
      return {{"state","usable"},{"x_m",usable_start+width/2},{"unknown_before_slot",unknown}};
    }
  }
  if (platform) {return {{"state",unknown?"unknown":"empty"}};}
  return {{"state",confirming || unknown?"unknown":"no_slot"}};
}
}
