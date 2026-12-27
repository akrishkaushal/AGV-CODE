#include "../firmware/velocity_control/velocity_control.ino"

void near(float actual, float expected) {
    assert(abs(actual - expected) < 1e-5f);
}

int main() {
    setup();
    float left, right;
    robot.inverseKinematics(0.30f, 0.50f, left, right);
    near(left, 0.24f);
    near(right, 0.36f);
    robot.inverseKinematics(0.0f, 1.0f, left, right);
    near(left, -0.12f);
    near(right, 0.12f);

    DifferentialDriveKinematics pose(0.24f);
    pose.forwardKinematics(0.24f, 0.36f, 0.2f);
    near(pose.getX(), 0.06f * cos(0.05f));
    near(pose.getY(), 0.06f * sin(0.05f));
    near(pose.getTheta(), 0.1f);
    for (int i = 0; i < 32; ++i) pose.forwardKinematics(left, right, 0.2f);
    near(pose.getTheta(), 6.5f - 2 * PI);

    Serial.input = {0.30, 0.50};
    nowMs = 199;
    loop();
    assert(Serial.output.str().empty());
    for (int i = 0; i < 468; ++i) forwardTick();
    nowMs = 200;
    loop();
    assert(Serial.output.str() == "0.031,0.000,0.000,0.157,0.157\n");
    assert(pins[6] > 0 && pins[9] > pins[6]);

    // Unequal speeds distinguish wheel feedback from body speed and yaw rate.
    for (int i = 0; i < 468; ++i) handlers[3]();
    nowMs = 400;
    loop();
    near(robot.getTheta(), PI * 0.01f / 0.24f);
    assert(Serial.output.str().find(",0.000,0.157\n") != std::string::npos);
}
