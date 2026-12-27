#include "../firmware/pid_tuning/pid_tuning.ino"

int main() {
    setup();
    nowMs = 200;
    loop();
    assert(Serial.output.str() == "Target_V:1.000,Actual_V:0.000\n");
    assert(pins[6] == 207 && pins[9] == 207);
    for (int i = 0; i < 10; ++i) {
        nowMs += 200;
        loop();
    }
    assert(pins[6] == 255 && pins[9] == 255);
}
