#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "kmpc/types.hpp"

namespace {

kmpc::CollectionRobotDeg robot(int id, const std::vector<double>& deg) {
  kmpc::CollectionRobotDeg row;
  row.robot_id = id;
  row.position_deg = deg.data();
  row.count = static_cast<int>(deg.size());
  return row;
}

}  // namespace

TEST(CollectionQ, DegreesMapByRobotIdNotMessageNames) {
  const std::vector<double> waist{10.0, 20.0, 30.0, 40.0};
  const std::vector<double> right(7, 90.0);
  const std::vector<double> left(7, -90.0);
  const std::vector<double> head(6, 5.0);
  const kmpc::CollectionRobotDeg rows[] = {
      robot(4, head),
      robot(1, right),
      robot(2, left),
      robot(3, waist),
  };
  kmpc::Vec18 q;
  std::vector<std::string> missing;
  EXPECT_TRUE(kmpc::q_from_collection_degrees(rows, 4, q, missing));
  EXPECT_TRUE(missing.empty());
  EXPECT_NEAR(q[0], kmpc::deg_to_rad(10.0), 1e-12);
  EXPECT_NEAR(q[3], kmpc::deg_to_rad(40.0), 1e-12);
  EXPECT_NEAR(q[kmpc::kSliceRight.begin], kmpc::deg_to_rad(90.0), 1e-12);
  EXPECT_NEAR(q[kmpc::kSliceLeft.begin + 6], kmpc::deg_to_rad(-90.0), 1e-12);
}

TEST(CollectionQ, ShortRobotLeavesThatJointMissing) {
  const std::vector<double> waist{1.0, 2.0, 3.0};
  const std::vector<double> right(7, 0.0);
  const std::vector<double> left(7, 0.0);
  const kmpc::CollectionRobotDeg rows[] = {
      robot(3, waist),
      robot(1, right),
      robot(2, left),
  };
  kmpc::Vec18 q;
  std::vector<std::string> missing;
  EXPECT_FALSE(kmpc::q_from_collection_degrees(rows, 3, q, missing));
  ASSERT_EQ(missing.size(), 1u);
  EXPECT_EQ(missing[0], "Chassis_Z_Joint4");
  EXPECT_NEAR(q[0], kmpc::deg_to_rad(1.0), 1e-12);
  EXPECT_DOUBLE_EQ(q[3], 0.0);
}

TEST(CollectionQ, NonFiniteSampleIsMissing) {
  std::vector<double> waist{0.0, 0.0, 0.0, 0.0};
  waist[1] = std::nan("");
  const std::vector<double> right(7, 0.0);
  const std::vector<double> left(7, 0.0);
  const kmpc::CollectionRobotDeg rows[] = {
      robot(3, waist),
      robot(1, right),
      robot(2, left),
  };
  kmpc::Vec18 q;
  std::vector<std::string> missing;
  EXPECT_FALSE(kmpc::q_from_collection_degrees(rows, 3, q, missing));
  ASSERT_EQ(missing.size(), 1u);
  EXPECT_EQ(missing[0], "Chassis_Y_Joint2");
}
