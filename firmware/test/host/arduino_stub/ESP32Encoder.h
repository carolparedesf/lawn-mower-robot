// Stub de la libreria ESP32Encoder para los tests de host: la cuenta la fija el test (Encoder::write)
#ifndef ESP32_ENCODER_STUB_H
#define ESP32_ENCODER_STUB_H
#include <cstdint>
enum class puType { UP, DOWN, NONE };
class ESP32Encoder {
public:
    static inline puType useInternalWeakPullResistors = puType::UP;
    void attachSingleEdge(int, int) {}
    int64_t getCount() const { return count_; }
    void setCount(int64_t c) { count_ = c; }
private:
    int64_t count_ = 0;
};
#endif
