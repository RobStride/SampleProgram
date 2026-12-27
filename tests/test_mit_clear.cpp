#include "fixture.h"
int main() {
    RobStride_Motor m(0x7F, true);
    m.ClearMITFaults();
    assert(sent.back().data[6] == 0xFF && sent.back().data[7] == 0xFB);
    m.QueryMITFaults();
    assert(sent.back().data[6] == 0x00 && sent.back().data[7] == 0xFB);
}
