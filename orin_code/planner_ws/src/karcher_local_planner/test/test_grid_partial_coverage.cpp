#include <gtest/gtest.h>
#include <karcher_local_planner/occupancy_grid_collision.hpp>

namespace {
class GridCoverage : public ::testing::Test {
 protected:
  nav_msgs::OccupancyGrid::Ptr message{new nav_msgs::OccupancyGrid};
  preview::ObstacleGridMap grid;
  preview::GridPolygon blocking{};
  std::size_t checks=0;
  void SetUp() override {
    message->info.width=message->info.height=10;
    message->info.resolution=1;
    message->data.assign(100,0);
    assign();
  }
  void assign(preview::Pose origin={{0,0},0}) { grid.assign(message,origin,100,50); }
  int check(const preview::GridPolygon& body,bool partial,bool unknown=false,std::size_t budget=1000) {
    checks=0;
    return grid.check(body,blocking,checks,budget,50,unknown,partial);
  }
};

TEST_F(GridCoverage, CoveredFootprintUnchanged) {
  auto body=preview::rectangle({{5,5},0},1,1,1);
  EXPECT_EQ(0,check(body,false));
  EXPECT_EQ(0,check(body,true));
  message->data[55]=100; assign();
  EXPECT_EQ(1,check(body,false));
  EXPECT_EQ(1,check(body,true));
}
TEST_F(GridCoverage, StrictExecutionStillRejectsPartialFootprint) {
  auto body=preview::rectangle({{9.5,5.5},0},1,1,0.4);
  message->data[59]=100; assign();
  EXPECT_EQ(2,check(body,false));
  EXPECT_EQ(0u,checks);
}
TEST_F(GridCoverage, PartialClearFootprintStillReportsMissingCoverage) {
  EXPECT_EQ(2,check(preview::rectangle({{9.5,5.5},0},1,1,0.4),true));
  EXPECT_GT(checks,0u);
}
TEST_F(GridCoverage, PartialFootprintCannotHideOccupiedCell) {
  message->data[59]=100; assign();
  EXPECT_EQ(1,check(preview::rectangle({{9.5,5.5},0},1,1,0.4),true));
}
TEST_F(GridCoverage, PartialFootprintPreservesUnknownCellPolicy) {
  message->data[59]=-1; assign();
  auto body=preview::rectangle({{9.5,5.5},0},1,1,0.4);
  EXPECT_EQ(2,check(body,true,false));
  EXPECT_EQ(1,check(body,true,true));
}
TEST_F(GridCoverage, EntirelyUncoveredFootprintDoesNotIndexGrid) {
  EXPECT_EQ(2,check(preview::rectangle({{1e12,5},0},1,1,1),true));
  EXPECT_EQ(0u,checks);
  EXPECT_EQ(2,check(preview::rectangle({{-1e12,5},0},1,1,1),true));
  EXPECT_EQ(0u,checks);
}
TEST_F(GridCoverage, RotatedMapStillDetectsPartialCollision) {
  message->data[59]=100; assign({{20,30},preview::PI/2});
  EXPECT_EQ(1,check(preview::rectangle({{14.5,39.5},preview::PI/2},1,1,0.4),true));
}
TEST_F(GridCoverage, CheckBudgetStillEnforced) {
  EXPECT_THROW(check(preview::rectangle({{9.5,5.5},0},1,1,0.4),true,false,0),std::runtime_error);
}
TEST_F(GridCoverage, MissingGridStillRejected) {
  preview::ObstacleGridMap empty;
  EXPECT_THROW(empty.check(preview::rectangle({{5,5},0},1,1,1),blocking,checks,1000,50,false,true),std::runtime_error);
}
} // namespace

int main(int argc,char** argv) {
  ::testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
