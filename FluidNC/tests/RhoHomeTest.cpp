#include <gtest/gtest.h>
#include "src/Kinematics/RhoHome.h"
#include <vector>

using Kinematics::runRhoHome;

TEST(RhoHome, DefaultStopsAfterSeek) {
    std::vector<float> moves;
    EXPECT_TRUE(runRhoHome(1.1f, 20, 0, [&](float y) { moves.push_back(y); return true; }));
    ASSERT_EQ(moves.size(), 1u);
    EXPECT_FLOAT_EQ(moves.front(), -1.1f);
}

TEST(RhoHome, CalibratedEndpointsInOriginalRadius) {
    std::vector<float> moves;
    EXPECT_TRUE(runRhoHome(1.1f, 19.76f, 0.14f, [&](float y) { moves.push_back(y); return true; }));
    ASSERT_EQ(moves.size(), 2u);
    EXPECT_FLOAT_EQ(moves.front(), -1.1f);
    EXPECT_NEAR(moves.back() * 19.76f / 20, 0.007f, 0.000001f);
    EXPECT_NEAR((moves.back() + 1) * 19.76f / 20, 0.995f, 0.000001f);
}

TEST(RhoHome, FailedMoveCannotHome) {
    for (int failAt : {1, 2}) {
        int calls = 0;
        EXPECT_FALSE(runRhoHome(1.1f, 20, 0.14f, [&](float) { return ++calls != failAt; }));
        EXPECT_EQ(calls, failAt);
    }
}

TEST(RhoHome, RejectInvalidCalibrationBeforeMoving) {
    auto unexpected = [](float) { ADD_FAILURE(); return true; };
    EXPECT_FALSE(runRhoHome(0, 20, 0, unexpected));
    EXPECT_FALSE(runRhoHome(1, 0, 0, unexpected));
    EXPECT_FALSE(runRhoHome(1, 20, -1, unexpected));
    EXPECT_FALSE(runRhoHome(1, 20, 20, unexpected));
    EXPECT_FALSE(runRhoHome(1, 20, NAN, unexpected));
}
