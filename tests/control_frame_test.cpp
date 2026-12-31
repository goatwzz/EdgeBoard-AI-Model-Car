#include "control_frame.hpp"
#include <iostream>

int main() {
    using smartcar::controlFrame;
    using smartcar::ControlFrame;
    const ControlFrame stop{0x42, 1, 12, 0,0,0,0, 0,0,0,0, 0x4f, 0};
    const ControlFrame right{0x42, 1, 12, 0,0,0x80,0x3f, 0,0,0,0xc0, 0xce, 0};
    const ControlFrame reverse{0x42, 1, 12, 0,0,0x80,0xbf, 0,0,0,0x40, 0xce, 0};
    if (controlFrame(0,0) != stop || controlFrame(1,-2) != right ||
        controlFrame(-1,2) != reverse) {
        std::cerr << "Control frame mismatch\n";
        return 1;
    }
    std::cout << "3 control frame cases passed\n";
}
