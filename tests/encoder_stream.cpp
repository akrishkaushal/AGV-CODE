#include "../firmware/encoder_stream/encoder_stream.ino"

int main() {
    setup();
    Serial.input = {-80, 120};
    forwardTick();
    nowMs = 49;
    loop();
    assert(pins[6] == 80 && pins[9] == 120);
    assert(pins[7] == LOW && pins[8] == HIGH);
    assert(pins[10] == HIGH && pins[11] == LOW);
    assert(Serial.output.str().empty());
    nowMs = 50;
    loop();
    assert(Serial.output.str() == "1,1\n");
    forwardTick();
    nowMs = 99;
    loop();
    assert(Serial.output.str() == "1,1\n");
    nowMs = 100;
    loop();
    assert(Serial.output.str() == "1,1\n2,2\n");

    // Check unsigned elapsed time across a millis() rollover.
    previousTime = ~0UL - 24;
    nowMs = 24;
    loop();
    assert(Serial.output.str() == "1,1\n2,2\n");
    nowMs = 25;
    loop();
    assert(Serial.output.str() == "1,1\n2,2\n2,2\n");

    Serial.input = {0, 0};
    loop();
    assert(pins[6] == 0 && pins[9] == 0);
}
