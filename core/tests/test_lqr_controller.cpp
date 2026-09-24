#include <gtest/gtest.h>

#include <cmath>

#include "morphflight/controllers/lqr_controller.hpp"

using namespace morphflight;

// Pendulum linearization:
//   theta_ddot = -(g/L)*theta - (c/(m*L^2))*theta_dot + (T/(m*L))*alpha
// A = [[0, 1], [-19.62, -0.2]]
// B = [[0], [40]]
static LqrController::Mat2 makeA() {
    return {{{0.0, 1.0}, {-19.62, -0.2}}};
}
static LqrController::Vec2 makeB() {
    return {0.0, 40.0};
}
static LqrController::Vec2 makeQ() {
    return {100.0, 10.0};
}
static constexpr double kR = 1.0;

TEST(LqrControllerTest, GainIsFiniteAndPositive) {
    LqrController lqr(makeA(), makeB(), makeQ(), kR);
    auto K = lqr.gain();

    EXPECT_TRUE(std::isfinite(K[0]));
    EXPECT_TRUE(std::isfinite(K[1]));
    EXPECT_GT(K[0], 0.0);
    EXPECT_GT(K[1], 0.0);
}

TEST(LqrControllerTest, PositiveThetaErrorGivesNegativeCorrection) {
    LqrController lqr(makeA(), makeB(), makeQ(), kR);
    double u = lqr.compute({1.0, 0.0});
    EXPECT_LT(u, 0.0);
}

TEST(LqrControllerTest, PositiveThetaDotErrorGivesNegativeCorrection) {
    LqrController lqr(makeA(), makeB(), makeQ(), kR);
    double u = lqr.compute({0.0, 1.0});
    EXPECT_LT(u, 0.0);
}

TEST(LqrControllerTest, ZeroStateGivesZeroControl) {
    LqrController lqr(makeA(), makeB(), makeQ(), kR);
    double u = lqr.compute({0.0, 0.0});
    EXPECT_NEAR(u, 0.0, 1e-12);
}

TEST(LqrControllerTest, LinearInState) {
    LqrController lqr(makeA(), makeB(), makeQ(), kR);
    double u1 = lqr.compute({0.5, 0.0});
    double u2 = lqr.compute({1.0, 0.0});
    EXPECT_NEAR(u2, 2.0 * u1, 1e-9);
}

TEST(LqrControllerTest, HeavierThetaPenaltyIncreasesGain) {
    auto K_light = LqrController(makeA(), makeB(), {1.0, 10.0}, kR).gain();
    auto K_heavy = LqrController(makeA(), makeB(), {1000.0, 10.0}, kR).gain();
    EXPECT_GT(K_heavy[0], K_light[0]);
}
