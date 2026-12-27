#include "k1muse_manager/inventory_store.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>

// One offline request, using exactly the manager's schema, lock and atomic writer.
int main(int argc,char ** argv)
{
  using Json=nlohmann::json;
  try {
    if(argc!=3) {throw std::invalid_argument("inventory_file expects warehouse_path and operation");}
    Json args;std::cin>>args;
    std::ifstream file(argv[1],std::ios::binary);
    if(!file) {throw std::runtime_error("warehouse_unavailable");}
    std::string text(65537,'\0');file.read(text.data(),text.size());text.resize(file.gcount());
    if(file.bad() || text.size()>65536) {throw std::runtime_error("warehouse_too_large");}
    const auto document=k1muse_manager::parse_warehouse_document(text);
    if(args.at("map_id")!=document.map_id) {throw std::runtime_error("map_changed");}
    const auto table=k1muse_manager::build_warehouse_table(document,{});
    k1muse_manager::InventoryStore store;store.load_inventory(argv[1],table);
    if(store.error()=="inventory_owner_active") {throw std::runtime_error(store.error());}
    const std::string operation=argv[2];Json result;
    if(operation=="inventory_get") {
      if(args.size()!=1) {throw std::invalid_argument("inventory_get expects map_id");}
      result=store.inventory_state(table);
    } else if(operation=="inventory_set") {
      const auto & quantity=args.at("quantity");
      if(args.size()!=5 || !quantity.is_number_integer() || quantity.get<double>()<0 ||
        quantity.get<double>()>INT32_MAX || !args.at("layer").is_number_integer()) {
        throw std::invalid_argument("quantity_or_layer_invalid");
      }
      const auto target=std::find_if(table.targets.begin(),table.targets.end(),[&](const auto & t) {
        return args.at("shelf_id")==t.shelf_id && args.at("layer")==t.layer &&
          args.at("drug")==t.drug && !t.drug.empty();
      });
      if(target==table.targets.end()) {throw std::invalid_argument("inventory_target_changed");}
      if(!store.error().empty()) {throw std::runtime_error(store.error());}
      result=store.set_inventory_quantity(target->shelf_id,target->layer,target->drug,quantity.get<int>());
    } else {throw std::invalid_argument("unsupported inventory operation");}
    std::cout<<result.dump()<<'\n';return 0;
  } catch(const std::exception & e) {
    std::cout<<Json{{"error",e.what()}}.dump()<<'\n';return 1;
  }
}
