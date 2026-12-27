#include "k1muse_perception/depth_restock.hpp"

#include <gtest/gtest.h>

namespace k1muse_perception
{
namespace
{
struct Scene
{
  sensor_msgs::msg::Image image;
  sensor_msgs::msg::CameraInfo camera;
  DepthImageView view;
  nlohmann::json sample{
    {"frame_id","optical"},{"cell_m",.02},{"evidence_margin_m",.009},
    {"bounds_m",{-.16,.16,-.08,.08,1.,1.08}},{"support_y_m",{-.08,.08}},
    {"width_m",.10},{"start_x_m",-.16},
    {"work_from_optical",{{"translation_m",{0.,0.,2.}},{"rotation_xyzw",{1.,0.,0.,0.}}}}};

  Scene()
  {
    image.width=camera.width=80;image.height=camera.height=60;
    image.step=2*image.width;image.encoding="16UC1";
    image.data.resize(image.step*image.height);
    camera.header.frame_id="optical";camera.k={120.,0.,40.,0.,120.,30.,0.,0.,1.};
    std::string error;
    EXPECT_TRUE(make_depth_view(image,view,error)) << error;
  }

  void paint(unsigned from,unsigned to,uint16_t millimetres)
  {
    for(unsigned row=0;row<image.height;++row) {
      for(unsigned u=from;u<to;++u) {
        const auto index=row*image.step+2*u;
        image.data[index]=millimetres&0xff;
        image.data[index+1]=millimetres>>8;
      }
    }
  }
};

TEST(DepthRestock, BareTableAndMissingReturns)
{
  Scene s;s.sample["purpose"]="platform";
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"unknown");
  s.paint(0,80,1000);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"empty");
  s.paint(32,45,940);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"present");
}

TEST(DepthRestock, ShelfSlotUsesClearCorridorWithoutMeasuringTheSupport)
{
  Scene s;s.sample["purpose"]="shelf_slot";
  s.sample.erase("support_y_m");
  s.paint(0,40,940);s.paint(40,80,1140);
  const auto slot=sample_restock(s.view,s.camera,s.sample);
  ASSERT_EQ(slot.at("state"),"usable");
  EXPECT_GT(slot.at("x_m").get<double>(),.04);
  s.paint(40,80,0);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"unknown");
}

TEST(DepthRestock, ReleaseNeedsDepthHitsInsideTheBoxVolume)
{
  Scene s;s.sample["purpose"]="shelf_confirm";s.paint(0,80,1000);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"unknown");
  s.paint(32,48,950);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"confirmed");
  s.paint(32,48,880);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"unknown");
}

TEST(DepthRestock, SlotReportsUnknownSpaceSkippedBeforeItsCentre)
{
  Scene s;s.sample["purpose"]="shelf_slot";
  s.paint(40,80,1140);
  const auto slot=sample_restock(s.view,s.camera,s.sample);
  ASSERT_EQ(slot.at("state"),"usable");
  EXPECT_EQ(slot.at("unknown_before_slot"),true);
  s.sample["start_x_m"]=.02;
  s.paint(40,80,981);
  EXPECT_EQ(sample_restock(s.view,s.camera,s.sample).at("state"),"no_slot");
}
}
}
