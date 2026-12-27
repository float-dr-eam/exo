// 直接跑仓库的 HCI 收包逻辑。只替换无线收发和更上层的 ATT/GAP。
#include <Arduino.h>
#include <cassert>
#include <cstdio>
#include <deque>
#include <vector>
#define _ATT_H_
#define _GAP_H_
#define _L2CAP_SIGNALING_H_
#define _HCI_TRANSPORT_INTERFACE_H_
#define ATT_CID 4
#define SIGNALING_CID 5
struct Transport {
    std::deque<int> input;
    bool reject = false;
    int begin() { return 1; }
    void end() {}
    void wait(unsigned long) {}
    bool available() const { return !input.empty(); }
    int read() { int v = input.front(); input.pop_front(); return v; }
    size_t write(const uint8_t*, size_t n) { return reject ? 0 : n; }
} HCITransport;
struct Upper {
    std::vector<uint8_t> data;
    bool connected(...) const { return true; }
    void setMaxMtu(int) {}
    void addConnection(...) {}
    void removeConnection(...) {}
    void handleLeAdvertisingReport(...) {}
    void handleData(uint16_t, size_t n, uint8_t* p) { data.assign(p, p + n); }
} ATT, GAP, L2CAPSignaling;
#include "../../lib/ArduinoBLE/src/utility/HCI.cpp"

int main() {
    uint16_t mtu;
    uint8_t capacity, value = 1;
    HCITransport.input = {4, 14, 7, 1, 2, 32, 0, 27, 0, 4};
    assert(HCI.readLeBufferSize(mtu, capacity) == 0 && capacity == 4);
    HCITransport.reject = true;
    assert(HCI.sendAclPkt(1, 4, 1, &value) < 0 && HCI.aclPendingPackets() == 0);
    HCITransport.reject = false;
    for (int i = 0; i < 4; ++i) assert(!HCI.sendAclPkt(1, 4, 1, &value));
    assert(!HCI.aclCanSend());
    assert(HCI.sendAclPkt(1, 4, 1, &value) < 0);
    // 完成数为零、完成事件残缺、ACL 长度错位，都不能凭空腾出发送位置。
    HCITransport.input = {4, 19, 5, 1, 1, 0, 0, 0, 4, 19, 1, 1, 2, 1, 0, 255, 255};
    HCI.poll();
    assert(HCI.aclPendingPackets() == 4 && HCI.aclPacketCapacity() == 4);
    assert(HCI.malformedPackets() == 2);
    HCITransport.input = {4, 19, 5, 1, 1, 0, 3, 0};
    HCI.poll();
    assert(HCI.aclPendingPackets() == 1);
    HCITransport.input = {2, 1, 32, 5, 0, 3, 0, 4, 0, 9, 2, 1, 16, 2, 0, 8, 7};
    HCI.poll();
    assert(ATT.data == std::vector<uint8_t>({9, 8, 7}));
    HCITransport.input = {2, 1, 16, 2, 0, 8, 7, 2, 1, 32, 4, 0, 255, 255, 4, 0};
    HCI.poll();
    assert(HCI.malformedPackets() == 4 && HCI.aclPacketCapacity() == 4);
    puts("PASS: HCI credits, timeout, malformed lengths and fragmented RX");
}
