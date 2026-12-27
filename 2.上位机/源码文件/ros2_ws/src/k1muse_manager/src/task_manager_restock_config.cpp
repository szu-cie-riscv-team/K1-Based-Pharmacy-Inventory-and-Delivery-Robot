#include "k1muse_manager/task_manager_node_impl.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>

namespace k1muse_manager
{
namespace
{
template<std::size_t N>
std::array<double,N> coefficients(const YAML::Node & node)
{
  const auto values=node.as<std::vector<double>>();
  if(values.size()!=N || !std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x);})) {
    throw std::runtime_error("invalid restock coordinate array");
  }
  std::array<double,N> result;
  std::copy(values.begin(),values.end(),result.begin());
  return result;
}

bool positive(double x) {return std::isfinite(x) && x>0;}
}

void TaskManagerNode::load_restock_config()
{
  if(config_file_.empty()) {return;}
  auto & c=restock_config_;
  try {
    const auto n=YAML::LoadFile(config_file_)["restock"];
    if(!n || !n["enabled"].as<bool>(false)) {return;}
    c.enabled=true;
    c.alignment_tolerance=n["alignment_tolerance_m"].as<double>(.02);
    c.alignment_yaw_tolerance=n["alignment_yaw_tolerance_rad"].as<double>(.08);
    if(!positive(c.alignment_tolerance) || !positive(c.alignment_yaw_tolerance)) {
      throw std::runtime_error("invalid restock alignment tolerances");
    }
    c.area=coefficients<4>(n["platform"]["pick_area_m"]);
    c.min_camera_to_marker=n["platform"]["min_camera_to_marker_m"].as<double>(config_.delivery.distance);
    if(!positive(c.min_camera_to_marker) || c.min_camera_to_marker>config_.delivery.distance) {
      throw std::runtime_error("invalid restock platform min_camera_to_marker_m");
    }
    c.surface=n["platform"]["surface_z_m"].as<double>();
    if(n["platform"]["extra_view_x_m"]) {c.extra_view=n["platform"]["extra_view_x_m"].as<double>();}
    c.cell=n["depth"]["cell_m"].as<double>();
    c.depth_margin=n["depth"]["evidence_margin_m"].as<double>();
    c.placement_margin=n["placement_margin_m"].as<double>();
    if(!positive(c.cell) || !positive(c.depth_margin) || !positive(c.placement_margin) ||
      !std::isfinite(c.surface) || (c.extra_view && (!std::isfinite(*c.extra_view) || std::abs(*c.extra_view)>.5)) ||
      c.area[1]-c.area[0]<c.cell || c.area[3]-c.area[2]<c.cell) {
      throw std::runtime_error("invalid restock platform/depth geometry");
    }
    const auto placement=n["placement_profile"];
    RestockBox shared_box{};
    double side_margin=0.,observe_offset=0.,place_offset=0.,release_y=0.,place_distance=0.;
    if(placement) {
      shared_box={coefficients<3>(placement["size_m"]),coefficients<3>(placement["release_tcp_offset_m"])};
      side_margin=placement["side_margin_m"].as<double>();
      observe_offset=placement["observe_lift_offset_m"].as<double>();
      place_offset=placement["place_lift_offset_m"].as<double>();
      release_y=placement["release_y_m"].as<double>();
      place_distance=placement["place_base_distance_m"].as<double>();
      if(!config_.geometry.lift_zero_height_m || !std::isfinite(side_margin) || side_margin<0 ||
        !std::all_of(shared_box.size.begin(),shared_box.size.end(),[&](double x){return x>=c.cell;})) {
        throw std::runtime_error("invalid restock placement profile");
      }
    } else {
      for(const auto & item:n["boxes"]) {
        const auto drug=item.first.as<std::string>();
        auto size=coefficients<3>(item.second["size_m"]);
        if(!std::all_of(size.begin(),size.end(),[&](double x){return x>=c.cell;})) {
          throw std::runtime_error("invalid restock box size: "+drug);
        }
        c.boxes.emplace(drug,RestockBox{size,coefficients<3>(item.second["release_tcp_offset_m"])});
      }
    }
    for(const auto & nlayer:n["layers"]) {
      const auto id=nlayer["shelf_id"].as<std::string>();const auto layer=nlayer["layer"].as<int>();
      const auto matches_layer=[&](const auto & x){return x.shelf_id==id && x.layer==layer;};
      const auto g=std::find_if(survey_layers_.begin(),survey_layers_.end(),matches_layer);
      const auto t=std::find_if(warehouse_.targets.begin(),warehouse_.targets.end(),matches_layer);
      if(g==survey_layers_.end() || t==warehouse_.targets.end() || !g->left_pose ||
        !g->left_qr || !g->left_qr->marker_id || !g->right_qr || !t->markers_available() || t->drug.empty() || (!placement && !c.boxes.count(t->drug)) ||
        std::any_of(c.layers.begin(),c.layers.end(),[&](const auto & x){return x.target==&*t;})) {
        throw std::runtime_error("invalid restock layer: "+id+"/"+std::to_string(layer));
      }
      RestockLayer entry{&*t,&*g,{},0.,0.,0.,0.,0.,{}};
      if(placement) {
        if(!nlayer["front_edge_y_m"]) {throw std::runtime_error("restock front edge not confirmed: "+id+"/"+std::to_string(layer));}
        entry.front_edge_y=nlayer["front_edge_y_m"].as<double>();
        const double base=warehouse_initial_lift(t->height_m,0.,*config_.geometry.lift_zero_height_m);
        const auto with_override=[&nlayer](const char * key,double fallback) {
          const auto value=nlayer[key];return value ? value.as<double>() : fallback;
        };
        entry.band=nlayer["band_x_m"] ? coefficients<2>(nlayer["band_x_m"]) :
          std::array<double,2>{g->left_qr->x_m+side_margin,g->right_qr->x_m-side_margin};
        entry.release_y=with_override("release_y_m",release_y);
        entry.observe_lift=base+with_override("observe_lift_offset_m",observe_offset);
        entry.place_lift=base+with_override("place_lift_offset_m",place_offset);
        entry.place_distance=with_override("place_base_distance_m",place_distance);
        c.boxes.try_emplace(t->drug,shared_box);
      } else {
        entry.band=coefficients<2>(nlayer["band_x_m"]);
        entry.front_edge_y=nlayer["front_edge_y_m"].as<double>(0.0);
        entry.release_y=nlayer["release_y_m"].as<double>();
        entry.observe_lift=nlayer["observe_lift_z_m"].as<double>();
        entry.place_lift=nlayer["place_lift_z_m"].as<double>();
        entry.place_distance=nlayer["place_base_distance_m"].as<double>();
      }
      if(nlayer["reference_y_m"]) {entry.reference_y=nlayer["reference_y_m"].as<double>();}
      const auto & box=c.boxes.at(t->drug).size;
      const double lip=entry.release_y-box[1]/2;
      const auto lift_ok=[](double z){return z>=kLiftMinM && z<=kLiftMaxM;};
      if(entry.band[0]<g->left_qr->x_m || entry.band[1]>g->right_qr->x_m ||
        entry.band[1]-entry.band[0]<box[0]+2*c.placement_margin || lip<0 ||
        !std::isfinite(lip) || (placement && entry.release_y+box[1]/2>t->depth_m) ||
        !positive(entry.place_distance) ||
        !positive(config_.observation_distance-entry.front_edge_y) ||
        !config_.geometry.camera_xy || entry.place_distance>=config_.observation_distance+(*config_.geometry.camera_xy)[0] ||
        !lift_ok(entry.observe_lift) || !lift_ok(entry.place_lift) ||
        (entry.reference_y && (!std::isfinite(*entry.reference_y) || *entry.reference_y<entry.release_y+box[1]/2))) {
        throw std::runtime_error("invalid restock layer geometry: "+id+"/"+std::to_string(layer));
      }
      c.layers.push_back(entry);
    }
    std::sort(c.layers.begin(),c.layers.end(),[](const auto & a,const auto & b){return a.target<b.target;});
    if(c.layers.empty()) {throw std::runtime_error("restock requires calibrated layers");}
    if(const auto test=n["placement_test"]) {
      const auto shelf=test["shelf_id"].as<std::string>();
      const auto layer=test["layer"].as<int>();
      const auto row=std::find_if(c.layers.begin(),c.layers.end(),[&](const auto & l) {
        return l.target->shelf_id==shelf && l.target->layer==layer;
      });
      if(row==c.layers.end()) {throw std::runtime_error("placement test requires a calibrated restock layer");}
      c.placement_test=&*row;
    }
    const auto has_layer=[&c](const std::string & drug) {
      return std::any_of(c.layers.begin(),c.layers.end(),[&drug](const auto & l){return l.target->drug==drug;});
    };
    c.drug_override=n["drug_override"].as<std::string>("");
    if(!c.drug_override.empty()) {
      if(!has_layer(c.drug_override)) {
        throw std::runtime_error("restock override has no calibrated layer: "+c.drug_override);
      }
    } else {
      const auto mapping=n["yolo_drug_map"];
      if(!mapping.IsMap() || !mapping.size()) {throw std::runtime_error("restock requires yolo_drug_map");}
      for(const auto & entry:mapping) {
        const auto label=entry.first.as<std::string>();const auto drug=entry.second.as<std::string>();
        if(label.empty() || !has_layer(drug)) {
          throw std::runtime_error("restock mapping has no calibrated layer: "+drug);
        }
        c.class_drug.emplace(label,drug);
      }
    }
  } catch(const std::exception & e) {c.error=e.what();}
}
}  // namespace k1muse_manager
