// Host stubs for code that needs the platform clock / RNG.
#include <cstdint>

namespace espmeshmesh {
uint32_t g_fake_millis = 0;
uint32_t g_fake_random = 0x12345678;
uint32_t millis() { return g_fake_millis; }
uint32_t random_uint32() { return g_fake_random; }
}  // namespace espmeshmesh
